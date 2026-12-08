#ifndef SEND_NAVIGATION_GOAL_BEHAVIOUR_HPP
#define SEND_NAVIGATION_GOAL_BEHAVIOUR_HPP

#include <behaviortree_ros2/bt_topic_pub_node.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

using namespace BT;

/**
 * Publishes a geometry_msgs/msg/PoseStamped navigation goal onto /goal_pose
 * so the ROS 2 Nav2 stack plans and drives the robot to the target object.
 */
class SendNavigationGoalBehaviour : public RosTopicPubNode<geometry_msgs::msg::PoseStamped>
{
public:
    /**
     * Forwards construction parameters to RosTopicPubNode, which manages the
     * underlying ROS 2 PoseStamped publisher.
     */
    SendNavigationGoalBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Combines RosTopicPubNode's built-in topic_name port with the goal_pose
     * input port read from the blackboard.
     */
    static PortsList providedPorts();

    /**
     * Fills the outgoing PoseStamped message from the goal_pose input port;
     * returns false to abort publishing if no goal is present.
     */
    virtual bool setMessage(geometry_msgs::msg::PoseStamped& msg) override;
};

#endif
