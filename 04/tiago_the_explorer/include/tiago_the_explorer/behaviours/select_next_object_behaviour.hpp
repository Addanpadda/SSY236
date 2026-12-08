#ifndef SELECT_NEXT_OBJECT_BEHAVIOUR_HPP
#define SELECT_NEXT_OBJECT_BEHAVIOUR_HPP

#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "robot_swiss_knife_msgs/srv/get_fluent_assertions.hpp"

using namespace BT;

/**
 * Selects the next discovered object for the robot to patrol to in a continuous
 * round-robin cycle (including the seed target objects and any additional objects
 * whose proxy poses were stored during exploration).
 */
class SelectNextObjectBehaviour : public SyncActionNode
{
public:
    /**
     * Initialises the behaviour, KB service client, and TF listener used to track
     * discovered objects and the robot's current pose.
     */
    SelectNextObjectBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Declares the input ports (objects_to_patrol, kb_fluent_assertion_srv_name)
     * and output port (target_object) exposed to the Behaviour Tree XML.
     */
    static PortsList providedPorts();

    /**
     * Refreshes the patrol list with any newly discovered objects and outputs
     * the next round-robin target object name to the blackboard.
     */
    NodeStatus tick() override;

private:
    /**
     * Appends an object name to objects_to_patrol if it is a valid scene object
     * and not already present in the patrol list.
     */
    void add_unique_object(const std::string& obj_name);

    /**
     * Parses a semicolon-separated string (e.g. "bowl;coke_can") and adds each
     * entry to the patrol list.
     */
    void extract_objects_from_str(const std::string& objects_str);

    /**
     * Periodically caches map -> <object> proxy positions published during
     * exploration so they remain available after exploration stops broadcasting TF.
     */
    void cache_object_transforms();

    /**
     * Queries TF (and the Knowledge Base) to add any additional scene objects
     * whose proxy poses were stored during exploration.
     */
    void refresh_discovered_objects();

    rclcpp::Node::SharedPtr node;
    rclcpp::Client<robot_swiss_knife_msgs::srv::GetFluentAssertions>::SharedPtr kb_client;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;
    rclcpp::TimerBase::SharedPtr cache_timer;

    std::mutex mutex;
    std::unordered_map<std::string, std::pair<double, double>> cached_xy;
    std::string last_target_object;
    std::string kb_srv_name;
    std::vector<std::string> objects_to_patrol;
    bool seed_parsed;
    size_t next_object_index;
};

#endif
