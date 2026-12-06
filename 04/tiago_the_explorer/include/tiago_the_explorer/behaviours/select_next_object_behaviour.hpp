#ifndef SELECT_NEXT_OBJECT_BEHAVIOUR_HPP
#define SELECT_NEXT_OBJECT_BEHAVIOUR_HPP

#include <string>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

using namespace BT;

/**
 * A behaviour that selects the next object the robot should patrol to
 * in a round-robin order over the semicolon-separated objects_to_patrol port.
 */
class SelectNextObjectBehaviour : public SyncActionNode
{
public:
    SelectNextObjectBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * objects_to_patrol (std::string)
     * - Output ports:
     *     * target_object (std::string)
     */
    static PortsList providedPorts();

    NodeStatus tick() override;
private:
    void extract_objects_from_str(const std::string& objects_str);

    rclcpp::Node::SharedPtr node;
    std::vector<std::string> objects_to_patrol;
    size_t next_object_index;
};

#endif

