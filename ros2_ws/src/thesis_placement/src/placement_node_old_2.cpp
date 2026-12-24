#include "./../include/placement_node_old_2.hpp"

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
        const std::string & description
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

    void PlacementNode::image_callback(sensor_msgs::msg::Image::ConstSharedPtr image_msg)
    {
        if (!image_msg)
        {
            RCLCPP_WARN
            (
                get_logger(),
                "Received a null image message; ignoring it"
            );
            return;
        }

        if (processing_goal) 
        {
            return;
        }
        processing_goal = true;
        auto request = std::make_shared<thesis_interfaces::srv::GetResourceSnapshot::Request>();
        if(!resource_client_->service_is_ready())
        {
            failActiveRequest("Resource gathering service is unavailable.");
        }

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
        // RunPerception::Goal goal;
        active_goal_.task_id = task_id_counter++;
        active_goal_.image = *image_msg;

        active_request_id_ = "request_" + std::to_string(active_goal_.task_id);
        active_image_id_ = "image_" + std::to_string(active_goal_.task_id);


        active_execution_mode_ = active_goal_.target_execution;
        
        const auto image_width = image_msg->width;
        const auto image_height = image_msg->height;
        const auto image_size = image_msg->data.size();

        RCLCPP_INFO
        (
            get_logger(),
            "Image received: %u x %u, size: %zu bytes; selected target: %s; task ID: %llu",
            image_width,
            image_height,
            image_size,
            active_execution_mode_.c_str(),
            static_cast<unsigned long long>(active_goal_.task_id)
        );

        task_start_time = std::chrono::steady_clock::now();

        // REQUEST_STARTED is the placement-side start of the end-to-end request.
        publishMetricEvent
        (
            "REQUEST_STARTED",
            active_request_id_,
            active_execution_mode_,
            active_image_id_,
            "",
            0.0,
            "",
            "Image received by placement node; perception request created"
        );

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
        
        // Check the server selected for this request, if its active we go for edge if no we go for local
        const auto selected_client = (active_execution_mode_ == "EDGE" ? Edge_perception_action_client : Local_perception_action_client);

        if (!selected_client->action_server_is_ready())
        {
            failActiveRequest("Selected perception action server is unavailable: " + active_execution_mode_);
            return;
        }
        //sending the goal options with the callbacks of the response and the result to the chosen perception node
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
            //sending the goal itself with its options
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
            "edge_density",
            perception_result.edge_density,
            "percent",
            "Percentage of non-zero pixels in the Canny edge image"
        );

        // Zero indicates that these measurements were not obtained.
        // Do not publish unavailable dimensions or pixel counts.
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
                "Width of the processed edge image"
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
                "Height of the processed edge image"
            );
        }

        if (perception_result.feature_count > 0)
        {
            publishMetricEvent
            (
                "PERCEPTION_RESULT_RECEIVED",
                request_id,
                execution_mode,
                image_id,
                "edge_pixel_count",
                static_cast<double>(perception_result.feature_count),
                "pixels",
                "Number of non-zero pixels in the Canny edge image"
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

    void PlacementNode::resourceResponse_callback(rclcpp::Client<thesis_interfaces::srv::GetResourceSnapshot>::SharedFuture future)
    {
        const auto response = future.get();
        const auto & snapshot = response->snapshot;

        if(!snapshot.robot_available && !snapshot.edge_available)
        {
            RCLCPP_WARN
            (
                get_logger(),
                "BOTH EDGE AND ROBOT SNAPSHOTS ARE NOT AVAIL"
            );
            return;
        }

    }

}  // namespace thesis_placement