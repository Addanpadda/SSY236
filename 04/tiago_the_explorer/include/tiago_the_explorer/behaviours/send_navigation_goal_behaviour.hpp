#ifndef SEND_NAVIGATION_GOAL_BEHAVIOUR_HPP
#define SEND_NAVIGATION_GOAL_BEHAVIOUR_HPP

#include <behaviortree_ros2/bt_topic_pub_node.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

using namespace BT;

/**
 * A behaviour that publishes a geometry_msgs/msg/PoseStamped navigation goal
 * (e.g. on /goal_pose) to the ROS navigation stack.
 */
class SendNavigationGoalBehaviour : public RosTopicPubNode<geometry_msgs::msg::PoseStamped>
{
public:
    SendNavigationGoalBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * topic_name (std::string, inherited via providedBasicPorts)
     *     * goal_pose (geometry_msgs::msg::PoseStamped)
     */
    static PortsList providedPorts();

    /**
     * Populates the outgoing PoseStamped message from the goal_pose input port.
     */
    virtual bool setMessage(geometry_msgs::msg::PoseStamped& msg) override;
};

#endif

