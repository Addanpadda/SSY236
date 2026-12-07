#include "tiago_the_explorer/behaviours/check_frontier_exhausted_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

CheckFrontierExhaustedBehaviour::CheckFrontierExhaustedBehaviour(
    const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{}

PortsList CheckFrontierExhaustedBehaviour::providedPorts()
{
    return { InputPort<bool>("exploration_exhausted") };
}

NodeStatus CheckFrontierExhaustedBehaviour::tick()
{
    bool exhausted = false;
    if (this->getInput("exploration_exhausted", exhausted) && exhausted)
    {
        RCLCPP_INFO_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 5000,
                             "Bounded exploration zone exhausted; engaging patrolling mode.");
        return NodeStatus::SUCCESS;
    }
    return NodeStatus::FAILURE;
}

CreateRosNodePlugin(CheckFrontierExhaustedBehaviour, "CheckFrontierExhaustedBehaviour");
