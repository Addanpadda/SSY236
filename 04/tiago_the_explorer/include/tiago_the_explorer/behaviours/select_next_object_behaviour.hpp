#ifndef SELECT_NEXT_OBJECT_BEHAVIOUR_HPP
#define SELECT_NEXT_OBJECT_BEHAVIOUR_HPP

#include <string>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "robot_swiss_knife_msgs/srv/get_fluent_assertions.hpp"

using namespace BT;

/**
 * A behaviour that dynamically maintains the list of all discovered objects
 * (from the knowledge base, TF transforms, and the configured seed list) and
 * selects the next patrol target in a continuous round-robin loop.
 */
class SelectNextObjectBehaviour : public SyncActionNode
{
public:
    SelectNextObjectBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * objects_to_patrol (std::string) - semicolon-separated seed objects (optional)
     *     * kb_fluent_assertion_srv_name (std::string, default "/kb/get_fluent_assertions")
     * - Output ports:
     *     * target_object (std::string)
     */
    static PortsList providedPorts();

    NodeStatus tick() override;
private:
    void add_unique_object(const std::string& obj_name);
    void extract_objects_from_str(const std::string& objects_str);
    void refresh_discovered_objects();

    rclcpp::Node::SharedPtr node;
    rclcpp::Client<robot_swiss_knife_msgs::srv::GetFluentAssertions>::SharedPtr kb_client;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    std::string kb_srv_name;
    std::vector<std::string> objects_to_patrol;
    bool seed_parsed;
    size_t next_object_index;
};

#endif
