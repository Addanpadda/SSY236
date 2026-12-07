#ifndef CHECK_FRONTIER_EXHAUSTED_BEHAVIOUR_HPP
#define CHECK_FRONTIER_EXHAUSTED_BEHAVIOUR_HPP

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

using namespace BT;

/**
 * Checks whether autonomous frontier exploration has reached its hard zone/goal/time
 * limit, allowing the behaviour tree to cleanly transition to patrolling mode rather
 * than exploring infinitely.
 */
class CheckFrontierExhaustedBehaviour : public SyncActionNode
{
public:
    CheckFrontierExhaustedBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    static PortsList providedPorts();

    NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node;
};

#endif
