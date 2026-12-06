#ifndef CHECK_GOAL_REACHED_BEHAVIOUR_HPP
#define CHECK_GOAL_REACHED_BEHAVIOUR_HPP

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>

#include <geometry_msgs/msg/pose_stamped.hpp>

using namespace BT;

/**
 * A stateful behaviour that monitors the robot's pose in TF and returns
 * RUNNING while the robot is moving toward goal_pose, and SUCCESS once it
 * is within distance_tolerance_m of the goal.
 */
class CheckGoalReachedBehaviour : public StatefulActionNode
{
public:
    CheckGoalReachedBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * goal_pose (geometry_msgs::msg::PoseStamped)
     *     * distance_tolerance_m (double, default 0.3)
     */
    static PortsList providedPorts();

    NodeStatus onStart() override;
    NodeStatus onRunning() override;
    void onHalted() override;
private:
    NodeStatus check_goal_reached();

    rclcpp::Node::SharedPtr node;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    geometry_msgs::msg::PoseStamped goal_pose;
    double distance_tolerance_m;
};

#endif

