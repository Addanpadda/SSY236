#include "tiago_the_explorer/behaviours/check_goal_reached_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <cmath>

CheckGoalReachedBehaviour::CheckGoalReachedBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: StatefulActionNode(name, conf), node(params.nh), distance_tolerance_m(0.3)
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
}

PortsList CheckGoalReachedBehaviour::providedPorts()
{
    return { InputPort<geometry_msgs::msg::PoseStamped>("goal_pose"),
             InputPort<double>("distance_tolerance_m", 0.3, "Distance (in meters) below which the goal is considered reached") };
}

NodeStatus CheckGoalReachedBehaviour::onStart()
{
    if (!this->getInput("goal_pose", this->goal_pose))
    {
        RCLCPP_ERROR(this->node->get_logger(), "No goal_pose provided to CheckGoalReachedBehaviour.");
        return NodeStatus::FAILURE;
    }
    this->getInput("distance_tolerance_m", this->distance_tolerance_m);

    RCLCPP_INFO(this->node->get_logger(),
                "Monitoring robot arrival at (%.2f, %.2f) within %.2f m.",
                this->goal_pose.pose.position.x, this->goal_pose.pose.position.y,
                this->distance_tolerance_m);
    return this->check_goal_reached();
}

NodeStatus CheckGoalReachedBehaviour::onRunning()
{
    return this->check_goal_reached();
}

void CheckGoalReachedBehaviour::onHalted()
{
    RCLCPP_WARN(this->node->get_logger(), "Goal monitoring was halted before the robot reached the goal.");
}

NodeStatus CheckGoalReachedBehaviour::check_goal_reached()
{
    const std::string goal_frame =
        this->goal_pose.header.frame_id.empty() ? "map" : this->goal_pose.header.frame_id;

    geometry_msgs::msg::TransformStamped robot_transform;
    try
    {
        robot_transform = this->tf_buffer->lookupTransform(goal_frame, "base_link", tf2::TimePointZero);
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_WARN(this->node->get_logger(),
                    "Could not transform base_link to %s: %s",
                    goal_frame.c_str(), ex.what());
        return NodeStatus::RUNNING;
    }

    const double dx = this->goal_pose.pose.position.x - robot_transform.transform.translation.x;
    const double dy = this->goal_pose.pose.position.y - robot_transform.transform.translation.y;
    const double distance = std::sqrt((dx * dx) + (dy * dy));

    if (distance < this->distance_tolerance_m)
    {
        RCLCPP_INFO(this->node->get_logger(), "Navigation goal reached (distance: %.2f m).", distance);
        return NodeStatus::SUCCESS;
    }

    RCLCPP_INFO(this->node->get_logger(), "Distance remaining to goal: %.2f m.", distance);
    return NodeStatus::RUNNING;
}

CreateRosNodePlugin(CheckGoalReachedBehaviour, "CheckGoalReachedBehaviour");

