#include "./../include/perception_edge_node.hpp"
#include <thread>
#include <memory>
#include <exception>
#include <functional>
#include <chrono>

using namespace thesis_perception_edge ;

PerceptionEdgeNode::PerceptionEdgeNode() :rclcpp::Node("perception_edge_node")
{
    /*
    1.constructer executes : perception edge node instance is created and logging
    2.create a server action() : creating an action server with all callbacks

    */
    RCLCPP_INFO
    (
        this->get_logger(),
        "Edge Perception Node has been initialized"
    );
    edge_action_server = rclcpp_action::create_server<RunPerception>
                                (
                                    this,
                                    "run_perception",
                                    std::bind
                                    (
                                        &PerceptionEdgeNode::handle_goal,
                                        this,
                                        std::placeholders::_1,
                                        std::placeholders::_2
                                    ),
                                    std::bind
                                    (
                                        &PerceptionEdgeNode::handle_cancel,
                                        this,
                                        std::placeholders::_1
                                    ),
                                    std::bind
                                    (
                                        &PerceptionEdgeNode::handle_accepted,
                                        this,
                                        std::placeholders::_1
                                    )
                                );
    
    RCLCPP_INFO
    (
        this->get_logger(),
        "Edge RunPerception action server is ready"
    );
}


rclcpp_action::CancelResponse PerceptionEdgeNode::handle_cancel(const std::shared_ptr<GoalHandleRunPerception> goal_handle)
{
    // if(goal_handle->is_active())
    // {
    //     RCLCPP_INFO(this->get_logger(),"CANCEL REQUEST received for task id %lu and the task is still active ",goal_handle->get_goal()->task_id);
    //     RCLCPP_INFO(this->get_logger(),"CANCEL REQUEST is executed for task id %lu",goal_handle->get_goal()->task_id));
    //     goal_handle->abort();
    //     return rclcpp_action::CancelResponse::ACCEPT;
    // }
    RCLCPP_INFO
    (
        this->get_logger(),
        "CANCEL REQUEST RECEIVED FOR TASK ID %lu and rejected",
        goal_handle->get_goal()->task_id
    );

    return rclcpp_action::CancelResponse::REJECT;
}

rclcpp_action::GoalResponse PerceptionEdgeNode::handle_goal(const rclcpp_action::GoalUUID & /*uuid*/ , std::shared_ptr<const RunPerception::Goal> goal)
{
    // if(goal_handle->is_active())
    // {
    //     RCLCPP_INFO(this->get_logger(),"CANCEL REQUEST received for task id %lu and the task is still active ",goal_handle->get_goal()->task_id);
    //     RCLCPP_INFO(this->get_logger(),"CANCEL REQUEST is executed for task id %lu",goal_handle->get_goal()->task_id));
    //     goal_handle->abort();
    //     return rclcpp_action::CancelResponse::ACCEPT;
    // }
    RCLCPP_INFO
    (
        this->get_logger(),
        "Goal Received for task ID : %lu ",
        goal->task_id
    );

    if(goal->target_execution != "EDGE")
    {
        RCLCPP_WARN
        (
            this->get_logger(),
            "Rejecting goal : TARGET is not EDGE"
        );
        
        return rclcpp_action::GoalResponse::REJECT;
    }
    // {
    //     // ensuring only one callback at a time can inspect and modify the state of the  processing active
    //     std::lock_guard<std::mutex> lock(processing_mutex);

    //     if(processing_active)
    //     {
    //         RCLCPP_INFO(this->get_logger(),"Perception node is busy. Deffering goal.");
    //         return rclcpp_action::GoalResponse::ACCEPT_AND_DEFER;
    //     }
    //     processing_active = true;
    // }
    RCLCPP_INFO
    (
        this->get_logger(),
        "Goal Accepted"
    );
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void PerceptionEdgeNode::handle_accepted(const std::shared_ptr<GoalHandleRunPerception> goal_handle)
{
    RCLCPP_INFO
    (
        this->get_logger(),
        "task id %lu is accepted and being executed",
        goal_handle->get_goal()->task_id
    );
    std::thread
    (
        [this,goal_handle]()
        {
            execute_goal(goal_handle);
        }
    ).detach();
}

void PerceptionEdgeNode::execute_goal(const std::shared_ptr<GoalHandleRunPerception> goal_handle)
{
    using Clock = std::chrono::steady_clock;
    const auto execution_start = Clock::now();

    auto result = std::make_shared<RunPerception::Result>();
    result->task_id = goal_handle->get_goal()->task_id;
    result->success = false;
    result->message = "";

    result->processing_time_ms =0.0;
    result->image_conversion_time_ms = 0.0;
    result->total_execution_time_ms = 0.0;
    result->image_width = 0;
    result->image_height = 0;
    result->feature_count = 0;
    result->edge_density = 0.0;
    auto conversion_start = execution_start;
    bool conversion_attempted = false;

    try
    {
        // 1. Extract the ROS image from the action goal
        const sensor_msgs::msg::Image &raw_image = goal_handle->get_goal()->image;

        // Measure ROS image -> OpenCV image conversion.
        conversion_start = Clock::now();
        conversion_attempted = true;
        
        // 2. Convert ROS image to OpenCV image
        cv_bridge::CvImagePtr cv_image = cv_bridge::toCvCopy(raw_image,"bgr8");

        //calculating the conversion time of the image
        result->image_conversion_time_ms = std::chrono::duration<double,std::milli>(Clock::now() - conversion_start).count();
        
        // 3. Run the perception algorithm
        perception_algorithm::Perception_Result perception_result = image_processing_algorithm.Process_Image(cv_image->image);
        
        result->success = true;
        result->message = perception_result.message;
        result->processing_time_ms = perception_result.processing_time_ms;
        result->image_height = static_cast<uint32_t>(perception_result.image_height);
        result->image_width = static_cast<uint32_t>(perception_result.image_width);
        result->feature_count = static_cast<uint32_t>(perception_result.feature_count);
        result->edge_density = perception_result.edge_density;
        result->total_execution_time_ms = std::chrono::duration<double, std::milli>(Clock::now() - execution_start).count();
        
        // 5. Send successful result to the action client
        goal_handle->succeed(result);
        
        RCLCPP_INFO
        (
            this->get_logger(),
            "Task %lu completed successfully. "
            "Conversion: %.2f ms, Processing: %.2f ms, Total: %.2f ms",
            result->task_id,
            result->image_conversion_time_ms,
            result->processing_time_ms,
            result->total_execution_time_ms
        );
    }
    catch(const cv_bridge::Exception &exception)
    {
        // Record conversion time even if conversion throws an exception.
        if (conversion_attempted)
        {
            result->image_conversion_time_ms =std::chrono::duration<double, std::milli>(Clock::now() - conversion_start).count();
        }

        result->success = false;
        result->message = exception.what();

        result->total_execution_time_ms =std::chrono::duration<double, std::milli>(Clock::now() - execution_start).count();

        goal_handle->abort(result);

        RCLCPP_ERROR
        (
            this->get_logger(),
            "Image conversion failed for task %lu: %s",
            result->task_id,
            exception.what()
        );
    }
    catch(const std::exception &exception)
    {
        result->success = false;
        result->message = exception.what();

        result->total_execution_time_ms = std::chrono::duration<double, std::milli>(Clock::now() - execution_start).count();

        goal_handle->abort(result);
        RCLCPP_ERROR
        (
            this->get_logger(),
            "Perception execution failed for task %lu: %s",
            result->task_id,
            exception.what()
        );   
    }
}