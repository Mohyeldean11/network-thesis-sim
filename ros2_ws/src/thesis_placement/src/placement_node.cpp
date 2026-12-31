#include "./../include/placement_node.hpp"

#include <cmath>
#include <functional>
#include <regex>
#include <stdexcept>
#include <utility>

namespace thesis_placement
{

    PlacementNode::PlacementNode():rclcpp::Node("placement_node")
    {
        // All publishers participating in one experiment must use the same ID.
        experiment_id_ = declare_parameter<std::string>("experiment_id", "thesis_run");
        //creating a regex to check the formatting of the experiment name.
        static const std::regex valid_experiment_id("[A-Za-z0-9][A-Za-z0-9._-]{0,127}");

        if (!std::regex_match(experiment_id_, valid_experiment_id))
        {
            throw std::invalid_argument("experiment_id must match [A-Za-z0-9][A-Za-z0-9._-]{0,127}");
        }

        RCLCPP_INFO
        (
            get_logger(),
            "Placement node initialized for experiment '%s'",
            experiment_id_.c_str()
        );

        // Configure metrics communication with a queue depth of 1000   
        // and reliable message delivery.
        const auto metrics_qos = rclcpp::QoS(rclcpp::KeepLast(1000)).reliable();

        //creating a publisher for the metrics node to puplish the data from the placement node
        metric_publisher_ = create_publisher<thesis_interfaces::msg::MetricEvent>("/metrics/events", metrics_qos);

        //creating a client for the snapshot server
        resource_client_ = create_client<thesis_interfaces::srv::GetResourceSnapshot>("/get_resource_snapshot");

        //assigning an image subscriber and giving it to the camera raw message from ROS2 interface 
        //making the QOS as keep last 1 only
        //binding the callback function with only 1 argument
        image_subscription = create_subscription<sensor_msgs::msg::Image>
        (
            "/camera/image_raw",
            rclcpp::SensorDataQoS().keep_last(1),
            std::bind
            (
                &PlacementNode::image_callback,
                this,
                std::placeholders::_1
            )
        );
        //creating clients for each of the perception nodes : LOCAL . EDGE
        Local_perception_action_client = rclcpp_action::create_client<RunPerception>(this, "/local/run_perception");
        Edge_perception_action_client = rclcpp_action::create_client<RunPerception>(this, "/edge/run_perception");

        RCLCPP_INFO
        (
            get_logger(),
            "Image subscription, perception action clients and metrics publisher initialized"
        );
    }

    //publisher function that publishes all the data
    void PlacementNode::publishMetricEvent
    (
        const std::string & event_type,
        const std::string & request_id,
        const std::string & execution_mode,
        const std::string & image_id,
        const std::string & metric_name,
        double metric_value,
        const std::string & unit,
        const std::string & description,
        const std::string & metric_text
    )
    {
        //converting all the cpp data into a ROS event from
        thesis_interfaces::msg::MetricEvent event;
        event.timestamp = get_clock()->now();
        event.event_id = "placement_node_" + std::to_string(event_sequence_number_);
        event.experiment_id = experiment_id_;
        event.request_id = request_id;
        event.sequence_number = event_sequence_number_++;
        event.source_node = "placement_node";
        event.event_type = event_type;
        event.execution_mode = execution_mode;
        event.image_id = image_id;
        event.metric_name = metric_name;
        event.metric_value = metric_value;
        event.unit = unit;
        event.description = description;
        event.metric_text = metric_text;
        //publishing the shared pointer that carry the publisher of the metrics msg
        metric_publisher_->publish(event);
    }

    //clearing the last active request (will be used after finishing processing every publish or at failure)
    void PlacementNode::clearActiveRequest()
    {
        active_request_id_.clear();
        active_image_id_.clear();
        active_execution_mode_.clear();
    }
    
    //checking if the last active request is failing and if its clearing it will posting the reason
    void PlacementNode::failActiveRequest(const std::string & reason)
    {
        if (!active_request_id_.empty())
        {
            publishMetricEvent
            (
                "REQUEST_FAILED",
                active_request_id_,
                active_execution_mode_,
                active_image_id_,
                "",
                0.0,
                "",
                reason
            );
        }

        RCLCPP_ERROR
        (
            get_logger(),
            "%s",
            reason.c_str()
        );

        processing_goal = false;
        clearActiveRequest();
    }

    // Callback triggered whenever a new camera image is received.
    // It creates the request context and asks the resource node for a fresh snapshot.
    void PlacementNode::image_callback(sensor_msgs::msg::Image::ConstSharedPtr image_msg)
    {
        // Reject invalid image messages.
        if (!image_msg)
        {
            RCLCPP_WARN
            (
                get_logger(),
                "Received a null image message; ignoring it"
            );
            return;
        }

        // Preserve the single-active-request policy to avoid overwriting active_goal_.
        if (processing_goal)
        {
            return;
        }
        processing_goal = true;

        // Create and store the perception goal before starting the asynchronous request.
        // The goal must remain available after this callback returns.
        // RunPerception::Goal goal;  // Previous local goal; retained here for reference.
        active_goal_.task_id = task_id_counter++;
        active_goal_.image = *image_msg;

        // Keep the alternating policy temporarily as a baseline.
        // Resource measurements are collected now, but they do not influence this
        // baseline selection yet. The resource-aware policy will replace this later.
        if (!perception_choice)
        {
            active_goal_.target_execution = "EDGE";
            perception_choice = true;
        }
        else
        {
            active_goal_.target_execution = "LOCAL";
            perception_choice = false;
        }

        active_request_id_ = "request_" + std::to_string(active_goal_.task_id);
        active_image_id_ = "image_" + std::to_string(active_goal_.task_id);
        active_execution_mode_ = active_goal_.target_execution;

        // Capture image properties for logging and metrics.
        const auto image_width = image_msg->width;
        const auto image_height = image_msg->height;
        const auto image_size = image_msg->data.size();

        RCLCPP_INFO
        (
            get_logger(),
            "Image received: %u x %u, size: %zu bytes; baseline target: %s; task ID: %llu",
            image_width,
            image_height,
            image_size,
            active_execution_mode_.c_str(),
            static_cast<unsigned long long>(active_goal_.task_id)
        );

        // Start end-to-end timing before resource collection so its overhead is included.
        task_start_time = std::chrono::steady_clock::now();

        // Publish the beginning of the request lifecycle.
        publishMetricEvent
        (
            "REQUEST_STARTED",
            active_request_id_,
            active_execution_mode_,
            active_image_id_,
            "",
            0.0,
            "",
            "Image received by placement node; resource snapshot requested"
        );

        // Publish image metadata independently from the resource measurements.
        publishMetricEvent
        (
            "IMAGE_RECEIVED",
            active_request_id_,
            active_execution_mode_,
            active_image_id_,
            "image_size_bytes",
            static_cast<double>(image_size),
            "bytes",
            "width=" + std::to_string(image_width) +
            "; height=" + std::to_string(image_height) +
            "; encoding=" + image_msg->encoding
        );

        // Check that the resource service is available before sending the request.
        if (!resource_client_->service_is_ready())
        {
            failActiveRequest("Resource gathering service is unavailable.");
            return;
        }

        // The service request is empty: it asks the resource node to collect a fresh snapshot.
        auto request = std::make_shared<thesis_interfaces::srv::GetResourceSnapshot::Request>();

        try
        {
            // Request the snapshot asynchronously so this node's executor is not blocked.
            resource_client_->async_send_request
            (
                request,
                std::bind
                (
                    &PlacementNode::resourceResponse_callback,
                    this,
                    std::placeholders::_1
                )
            );

            RCLCPP_INFO
            (
                get_logger(),
                "Resource snapshot requested for task ID: %llu",
                static_cast<unsigned long long>(active_goal_.task_id)
            );
        }
        catch (const std::exception & error)
        {
            failActiveRequest(std::string("Failed to request resource snapshot: ") + error.what());
        }

        // Previous implementation selected a target and sent the perception action
        // directly inside image_callback(). 
        // That logic is now performed after the resource response is received.
        // see resourceResponse_callback() and endPerceptionGoal()
        /*
        // LEGACY: inline placement-decision event and perception action dispatch.
        publishMetricEvent
        (
            "PLACEMENT_DECIDED",
            active_request_id_,
            active_execution_mode_,
            active_image_id_,
            "",
            0.0,
            "",
            "policy=alternating_baseline; selected_target=" + active_execution_mode_
        );

        const auto selected_client =
            (active_execution_mode_ == "EDGE" ?
            Edge_perception_action_client : Local_perception_action_client);

        if (!selected_client->action_server_is_ready())
        {
            failActiveRequest("Selected perception action server is unavailable: " + active_execution_mode_);
            return;
        }

        rclcpp_action::Client<RunPerception>::SendGoalOptions send_goal_options;
        send_goal_options.goal_response_callback = std::bind
        (
            &PlacementNode::goal_response_callback,
            this,
            std::placeholders::_1
        );

        send_goal_options.result_callback = std::bind
        (
            &PlacementNode::result_callback,
            this,
            std::placeholders::_1
        );

        try
        {
            selected_client->async_send_goal(active_goal_, send_goal_options);
            RCLCPP_INFO
            (
                get_logger(),
                "Perception goal sent. Task ID: %llu",
                static_cast<unsigned long long>(active_goal_.task_id)
            );
        }
        catch (const std::exception & error)
        {
            failActiveRequest(std::string("Failed to send perception goal: ") + error.what());
        }
        */
    }

    // Callback invoked when the resource gathering service has completed its request.
    void PlacementNode::resourceResponse_callback(rclcpp::Client<thesis_interfaces::srv::GetResourceSnapshot>::SharedFuture future)
    {
        // Retrieve the service response and handle transport or server-side exceptions.
        auto response = thesis_interfaces::srv::GetResourceSnapshot::Response::SharedPtr{};
        try
        {
            response = future.get();
        }
        catch (const std::exception & error)
        {
            failActiveRequest(std::string("Resource snapshot request failed: ") + error.what());
            return;
        }

        if (!response)
        {
            failActiveRequest("Resource gathering service returned an empty response.");
            return;
        }

        // Extract the snapshot from the service response.
        const auto & snapshot = response->snapshot;

        RCLCPP_INFO
        (
            get_logger(),
            "Resource snapshot %u received | Robot available: %s | Edge reachable: %s | "
            "Robot metrics valid: %s | Network metrics valid: %s",
            snapshot.sequence_number,
            snapshot.robot_available ? "true" : "false",
            snapshot.edge_available ? "true" : "false",
            snapshot.robot_metrics_valid ? "true" : "false",
            snapshot.network_metrics_valid ? "true" : "false"
        );

        // Publish snapshot metadata and validity/availability flags to the existing
        // metrics event pipeline. MetricsNode writes these events to raw_events.csv.
        publishMetricEvent
        (
            "RESOURCE_SNAPSHOT_RECEIVED",
            active_request_id_,
            active_execution_mode_,
            active_image_id_,
            "resource_snapshot_sequence",
            static_cast<double>(snapshot.sequence_number),
            "count",
            "Sequence number of the resource snapshot"
        );

        publishMetricEvent
        (
            "RESOURCE_SNAPSHOT_RECEIVED",
            active_request_id_,
            active_execution_mode_,
            active_image_id_,
            "robot_available",
            snapshot.robot_available ? 1.0 : 0.0,
            "boolean",
            "Whether the robot-side resource collector is operational"
        );

        publishMetricEvent
        (
            "RESOURCE_SNAPSHOT_RECEIVED",
            active_request_id_,
            active_execution_mode_,
            active_image_id_,
            "edge_available",
            snapshot.edge_available ? 1.0 : 0.0,
            "boolean",
            "Whether the Edge PC is reachable from the robot"
        );

        publishMetricEvent
        (
            "RESOURCE_SNAPSHOT_RECEIVED",
            active_request_id_,
            active_execution_mode_,
            active_image_id_,
            "robot_metrics_valid",
            snapshot.robot_metrics_valid ? 1.0 : 0.0,
            "boolean",
            "Validity flag for the robot CPU and RAM measurements"
        );

        publishMetricEvent
        (
            "RESOURCE_SNAPSHOT_RECEIVED",
            active_request_id_,
            active_execution_mode_,
            active_image_id_,
            "edge_metrics_valid",
            snapshot.edge_metrics_valid ? 1.0 : 0.0,
            "boolean",
            "Validity flag for Edge CPU and RAM telemetry"
        );

        publishMetricEvent
        (
            "RESOURCE_SNAPSHOT_RECEIVED",
            active_request_id_,
            active_execution_mode_,
            active_image_id_,
            "network_metrics_valid",
            snapshot.network_metrics_valid ? 1.0 : 0.0,
            "boolean",
            "Validity flag for ping-derived network measurements; bandwidth is not currently measured"
        );

        // Publish robot CPU and RAM only when the collector marks those measurements valid.
        if (snapshot.robot_metrics_valid)
        {
            publishMetricEvent
            (
                "RESOURCE_SNAPSHOT_RECEIVED",
                active_request_id_,
                active_execution_mode_,
                active_image_id_,
                "robot_cpu_usage",
                static_cast<double>(snapshot.robot_cpu_usage),
                "percent",
                "Robot CPU utilization from the resource snapshot"
            );

            publishMetricEvent
            (
                "RESOURCE_SNAPSHOT_RECEIVED",
                active_request_id_,
                active_execution_mode_,
                active_image_id_,
                "robot_ram_usage",
                static_cast<double>(snapshot.robot_ram_usage),
                "percent",
                "Robot RAM utilization from the resource snapshot"
            );

            publishMetricEvent
            (
                "RESOURCE_SNAPSHOT_RECEIVED",
                active_request_id_,
                active_execution_mode_,
                active_image_id_,
                "robot_available_ram",
                static_cast<double>(snapshot.robot_available_ram),
                "bytes",
                "Available robot RAM in bytes"
            );
        }

        // Publish network packet loss when the ping-derived network measurements are valid.
        if (snapshot.network_metrics_valid)
        {
            publishMetricEvent
            (
                "RESOURCE_SNAPSHOT_RECEIVED",
                active_request_id_,
                active_execution_mode_,
                active_image_id_,
                "network_packet_loss",
                static_cast<double>(snapshot.network_packet_loss),
                "percent",
                "Packet loss measured from robot to Edge PC"
            );

            // RTT is only meaningful when the Edge host responded to the ping probe.
            if (snapshot.edge_available)
            {
                publishMetricEvent
                (
                    "RESOURCE_SNAPSHOT_RECEIVED",
                    active_request_id_,
                    active_execution_mode_,
                    active_image_id_,
                    "network_rtt_ms",
                    static_cast<double>(snapshot.network_rtt_ms),
                    "ms",
                    "Round-trip time from robot to Edge PC"
                );
            }
        }

        // Edge CPU and RAM are not yet collected. Publish them only after the Edge
        // collector is implemented and marks edge_metrics_valid as true.
        if (snapshot.edge_metrics_valid)
        {
            publishMetricEvent
            (
                "RESOURCE_SNAPSHOT_RECEIVED",
                active_request_id_,
                active_execution_mode_,
                active_image_id_,
                "edge_cpu_usage",
                static_cast<double>(snapshot.edge_cpu_usage),
                "percent",
                "Edge PC CPU utilization"
            );

            publishMetricEvent
            (
                "RESOURCE_SNAPSHOT_RECEIVED",
                active_request_id_,
                active_execution_mode_,
                active_image_id_,
                "edge_ram_usage",
                static_cast<double>(snapshot.edge_ram_usage),
                "percent",
                "Edge PC RAM utilization"
            );

            publishMetricEvent
            (
                "RESOURCE_SNAPSHOT_RECEIVED",
                active_request_id_,
                active_execution_mode_,
                active_image_id_,
                "edge_available_ram",
                static_cast<double>(snapshot.edge_available_ram),
                "bytes",
                "Available Edge PC RAM in bytes"
            );
        }

        // Bandwidth is deliberately not published as a measured value because the
        // current resource gathering algorithm does not measure it.
        // snapshot.network_bandwidth_mbps is therefore not used by placement yet.

        // The current alternating policy remains a temporary baseline.
        // The resource-aware decision algorithm will replace this selection later.
        publishMetricEvent
        (
            "PLACEMENT_DECIDED",
            active_request_id_,
            active_execution_mode_,
            active_image_id_,
            "",
            0.0,
            "",
            "policy=alternating_baseline; selected_target=" + active_execution_mode_ +
            "; resource_snapshot=" + std::to_string(snapshot.sequence_number)
        );

        // Dispatch the existing perception action only after the resource response
        // has been received and its measurements have been recorded.
        sendPerceptionGoal(active_goal_);
    }

    // Sends the already prepared perception goal to the selected Local or Edge action server.
    void PlacementNode::sendPerceptionGoal(const RunPerception::Goal & goal)
    {
        // Select the perception action client using the target stored in the goal.
        const auto selected_client = (goal.target_execution == "EDGE" ? Edge_perception_action_client : Local_perception_action_client);

        // Verify that the selected perception action server is available.
        if (!selected_client->action_server_is_ready())
        {
            failActiveRequest("Selected perception action server is unavailable: " + goal.target_execution);
            return;
        }

        // Configure callbacks for the action goal response and final result.
        rclcpp_action::Client<RunPerception>::SendGoalOptions send_goal_options;

        send_goal_options.goal_response_callback = std::bind
        (
            &PlacementNode::goal_response_callback,
            this,
            std::placeholders::_1
        );

        send_goal_options.result_callback = std::bind
        (
            &PlacementNode::result_callback,
            this,
            std::placeholders::_1
        );

        // Send the perception goal asynchronously.
        try
        {
            selected_client->async_send_goal(goal, send_goal_options);

            RCLCPP_INFO
            (
                get_logger(),
                "Perception goal sent. Task ID: %llu; target: %s",
                static_cast<unsigned long long>(goal.task_id),
                goal.target_execution.c_str()
            );
        }
        catch (const std::exception & error)
        {
            failActiveRequest(std::string("Failed to send perception goal: ") + error.what());
        }
    }

    //callback function for the respnse of the goal
    void PlacementNode::goal_response_callback(GoalHandleRunPerception::SharedPtr goal_handle)
    {
        if (!goal_handle) 
        {
            failActiveRequest("Perception action goal was rejected");
            return;
        }

        publishMetricEvent
        (
            "GOAL_ACCEPTED",
            active_request_id_,
            active_execution_mode_,
            active_image_id_,
            "",
            0.0,
            "",
            "Perception action server accepted the goal");

        RCLCPP_INFO
        (
            get_logger(), "Perception goal was accepted"
        );
    }


    void PlacementNode::result_callback(const GoalHandleRunPerception::WrappedResult & result)
    {
        const auto request_id = active_request_id_;
        const auto image_id = active_image_id_;
        const auto execution_mode = active_execution_mode_;

        // No action result payload means there are no measurements to collect.
        if (!result.result)
        {
            failActiveRequest("Perception action returned without a result payload");
            return;
        }

        const auto & perception_result = *result.result;

        // Publish a floating-point measurement only when it is finite
        // and non-negative.
        //creating a lamda
        //start of the lambda
        const auto publish_valid_double =
            [this, &request_id, &execution_mode, &image_id]
            (
                const std::string & metric_name,
                double value,
                const std::string & unit,
                const std::string & description
            )
            {
                if (std::isfinite(value) && value >= 0.0)
                {
                    publishMetricEvent
                    (
                        "PERCEPTION_RESULT_RECEIVED",
                        request_id,
                        execution_mode,
                        image_id,
                        metric_name,
                        value,
                        unit,
                        description
                    );
                }
                else
                {
                    RCLCPP_WARN
                    (
                        get_logger(),
                        "Skipping invalid measurement '%s': %f",
                        metric_name.c_str(),
                        value
                    );
                }
            };
            //end of the lambda
        // 1. Collect measurements before checking success.
        // This preserves valid partial measurements from failed executions.
        publish_valid_double
        (
            "action_reported_processing_time_ms",
            perception_result.processing_time_ms,
            "ms",
            "OpenCV algorithm processing duration"
        );

        publish_valid_double
        (
            "image_conversion_time_ms",
            perception_result.image_conversion_time_ms,
            "ms",
            "ROS image to OpenCV image conversion duration"
        );

        publish_valid_double
        (
            "perception_total_execution_time_ms",
            perception_result.total_execution_time_ms,
            "ms",
            "Complete execution duration inside the perception node"
        );

        publish_valid_double
        (
            "color_coverage",
            perception_result.color_coverage,
            "percent",
            "Percentage of image pixels classified within the configured color ranges"
        );

        // Image dimensions must be positive to be considered valid.
        // Zero colored pixels and zero detected regions are valid perception results.
        if (perception_result.image_width > 0)
        {
            publishMetricEvent
            (
                "PERCEPTION_RESULT_RECEIVED",
                request_id,
                execution_mode,
                image_id,
                "processed_image_width",
                static_cast<double>(perception_result.image_width),
                "pixels",
                "Width of the processed image"
            );
        }

        if (perception_result.image_height > 0)
        {
            publishMetricEvent
            (
                "PERCEPTION_RESULT_RECEIVED",
                request_id,
                execution_mode,
                image_id,
                "processed_image_height",
                static_cast<double>(perception_result.image_height),
                "pixels",
                "Height of the processed image"
            );
        }

        // if (perception_result.colored_pixel_count > 0)
        // {
        publishMetricEvent
        (
            "PERCEPTION_RESULT_RECEIVED",
            request_id,
            execution_mode,
            image_id,
            "colored_pixel_count",
            static_cast<double>(perception_result.colored_pixel_count),
            "pixels",
            "Number of pixels classified within the configured color ranges"
        );
        publishMetricEvent
        (
            "PERCEPTION_RESULT_RECEIVED",
            request_id,
            execution_mode,
            image_id,
            "detected_region_count",
            static_cast<double>(perception_result.detections.size()),
            "regions",
            "Number of geometrically filtered colored regions detected in the image"
        );
        // }

        // . Publish individual color detection events.
        for (const auto & detection : perception_result.detections)
        {
            publishMetricEvent
            (
                "COLOR_DETECTED",
                request_id,
                execution_mode,
                image_id,
                "detected_color",
                0.0,
                "label",
                "Detected colored region in the image",
                detection.color
            );
        }
        // 2. Handle the action outcome.
        switch (result.code)
        {
            case rclcpp_action::ResultCode::SUCCEEDED:
            {
                if (!perception_result.success)
                {
                    failActiveRequest("Perception reported failure: " + perception_result.message);
                    return;
                }

                RCLCPP_INFO
                (
                    get_logger(),
                    "Task %llu completed successfully: %s",
                    static_cast<unsigned long long>(perception_result.task_id),
                    perception_result.message.c_str()
                );

                // 3. Measure elapsed time observed by PlacementNode.
                const auto elapsed_time = 
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - task_start_time).count();

                publish_valid_double
                (
                    "placement_observed_elapsed_ms",
                    elapsed_time,
                    "ms",
                    "Steady-clock duration from image callback to action result callback"
                );

                // 4. Publish successful request lifecycle event.
                publishMetricEvent
                (
                    "REQUEST_SUCCEEDED",
                    request_id,
                    execution_mode,
                    image_id,
                    "",
                    0.0,
                    "",
                    "Perception action returned a successful result"
                );


                RCLCPP_INFO
                (
                    get_logger(),
                    "Processing: %.2f ms; conversion: %.2f ms; "
                    "perception total: %.2f ms; placement elapsed: %.2f ms",
                    perception_result.processing_time_ms,
                    perception_result.image_conversion_time_ms,
                    perception_result.total_execution_time_ms,
                    elapsed_time
                );

                break;
            }

            case rclcpp_action::ResultCode::ABORTED:
                failActiveRequest("Perception action was aborted: " + perception_result.message);
                return;

            case rclcpp_action::ResultCode::CANCELED:
                failActiveRequest("Perception action was canceled");
                return;

            default:
                failActiveRequest("Perception action returned an unknown result code");
                return;
        }

        processing_goal = false;
        clearActiveRequest();
    }

    // void PlacementNode::resourceResponse_callback(rclcpp::Client<thesis_interfaces::srv::GetResourceSnapshot>::SharedFuture future)
    // {
    //     const auto response = future.get();
    //     const auto & snapshot = response->snapshot;

    //     if(!snapshot.robot_available && !snapshot.edge_available)
    //     {
    //         RCLCPP_WARN
    //         (
    //             get_logger(),
    //             "BOTH EDGE AND ROBOT SNAPSHOTS ARE NOT AVAILABLE"
    //         );
    //         return;
    //     }

    // }

}  // namespace thesis_placement