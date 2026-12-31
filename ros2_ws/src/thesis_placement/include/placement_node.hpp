#ifndef PLACEMENT_NODE_HPP_
#define PLACEMENT_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <thesis_interfaces/action/run_perception.hpp>
#include <thesis_interfaces/msg/metric_event.hpp>
#include <thesis_interfaces/srv/get_resource_snapshot.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include <placement_algorithm.hpp>

namespace thesis_placement
{
    class PlacementNode : public rclcpp::Node
    {
    public:
        using RunPerception = thesis_interfaces::action::RunPerception;
        using GoalHandleRunPerception = rclcpp_action::ClientGoalHandle<RunPerception>;

        PlacementNode();
        ~PlacementNode() override = default;

    private:
        // Current implementation permits one perception request at a time.
        bool processing_goal{false};
        bool perception_choice{false}; // Existing alternating baseline: false -> EDGE, true -> LOCAL.

        // Resource snapshot service type used by the placement service client.
        // using GetResourceSnapshot = thesis_interfaces::srv::GetResourceSnapshot;

        // Store the perception goal while the asynchronous resource request is pending.
        RunPerception::Goal active_goal_;

        std::uint64_t task_id_counter{0};
        std::uint64_t event_sequence_number_{0};

        std::chrono::steady_clock::time_point task_start_time;

        std::string experiment_id_;
        std::string active_request_id_;
        std::string active_image_id_;
        std::string active_execution_mode_;

        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription;

        rclcpp_action::Client<RunPerception>::SharedPtr Edge_perception_action_client;
        rclcpp_action::Client<RunPerception>::SharedPtr Local_perception_action_client;

        rclcpp::Publisher<thesis_interfaces::msg::MetricEvent>::SharedPtr metric_publisher_;
        // Client used to request a fresh resource snapshot before dispatching perception.
        rclcpp::Client<thesis_interfaces::srv::GetResourceSnapshot>::SharedPtr resource_client_;

        void image_callback(sensor_msgs::msg::Image::ConstSharedPtr image_msg);
        void goal_response_callback(GoalHandleRunPerception::SharedPtr goal_handle);
        void result_callback(const GoalHandleRunPerception::WrappedResult & result);

        // Handles the resource snapshot returned by the service server.
        void resourceResponse_callback(rclcpp::Client<thesis_interfaces::srv::GetResourceSnapshot>::SharedFuture future);

        void sendPerceptionGoal(const RunPerception::Goal &goal);
        
        void publishMetricEvent
        (
            const std::string & event_type,
            const std::string & request_id,
            const std::string & execution_mode,
            const std::string & image_id,
            const std::string & metric_name = "",
            double metric_value = 0.0,
            const std::string & unit = "",
            const std::string & description = "",
            const std::string & metric_text = ""
        );

        void failActiveRequest(const std::string & reason);
        void clearActiveRequest();
    };
}  // namespace thesis_placement

#endif  // PLACEMENT_NODE_HPP_
