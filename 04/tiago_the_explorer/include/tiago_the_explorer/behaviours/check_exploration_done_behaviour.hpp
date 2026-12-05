#ifndef DONE_EXPLORATION_CHECKER_BEHAVIOUR_HPP
#define DONE_EXPLORATION_CHECKER_BEHAVIOUR_HPP

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include "robot_swiss_knife_msgs/srv/get_fluent_assertions.hpp"
#include "robot_swiss_knife_msgs/msg/fluent.hpp"

using namespace std::placeholders;
using namespace std::chrono_literals;
using namespace BT;

/**
 * A behaviour for interacting with a service of type robot_swiss_knife_msgs::srv::GetFluentAssertions.
 */
class CheckExplorationDoneBehaviour : public SyncActionNode
{
public:
    CheckExplorationDoneBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * kb_fluent_assertion_srv_name (std::string)
     *     * objects_to_find (std::string)
     */
    static PortsList providedPorts();

    NodeStatus tick() override;
private:
    void extract_objects_from_str(const std::string &objects_str);

    rclcpp::Node::SharedPtr node;
    rclcpp::Client<robot_swiss_knife_msgs::srv::GetFluentAssertions>::SharedPtr kb_fluent_assertion_client;

    std::string kb_fluent_assertion_srv_name;
    std::vector<std::string> objects_to_find;
};

#endif