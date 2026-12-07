#include "tiago_the_explorer/behaviours/send_navigation_goal_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

SendNavigationGoalBehaviour::SendNavigationGoalBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: RosTopicPubNode<geometry_msgs::msg::PoseStamped>(name, conf, params)
{}

PortsList SendNavigationGoalBehaviour::providedPorts()
{
    return providedBasicPorts({
        InputPort<geometry_msgs::msg::PoseStamped>("goal_pose")
    });
}

bool SendNavigationGoalBehaviour::setMessage(geometry_msgs::msg::PoseStamped& msg)
{
    geometry_msgs::msg::PoseStamped goal_pose;
    if (!this->getInput("goal_pose", goal_pose))
    {
        RCLCPP_ERROR(this->node_->get_logger(), "No goal_pose available to publish.");
        return false;
    }

    msg = goal_pose;
    // Use zero timestamp ("latest available transform") to avoid wall-clock vs Gazebo sim-time skew
    msg.header.stamp = rclcpp::Time(0, 0);
    if (msg.header.frame_id.empty())
    {
        msg.header.frame_id = "map";
    }

    RCLCPP_INFO(this->node_->get_logger(),
                "Publishing navigation goal (%.2f, %.2f) in frame %s.",
                msg.pose.position.x, msg.pose.position.y, msg.header.frame_id.c_str());
    return true;
}

CreateRosNodePlugin(SendNavigationGoalBehaviour, "SendNavigationGoalBehaviour");
