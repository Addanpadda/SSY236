#ifndef STORE_OBJECT_POSES_BEHAVIOUR_HPP
#define STORE_OBJECT_POSES_BEHAVIOUR_HPP

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "tiago_the_explorer/msg/object.hpp"

using namespace std::placeholders;
using namespace BT;

/**
 * A behaviour that publishes transforms for all visible objects.
 * All transforms are published in the "map" frame.
 */
class StoreObjectPosesBehaviour : public SyncActionNode
{
public:
    StoreObjectPosesBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * visible_objects (std::vector<tiago_the_explorer::msg::Object>)
     */
    static PortsList providedPorts();

    NodeStatus tick() override;
private:
    void get_current_robot_pose();

    rclcpp::Node::SharedPtr node;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;

    geometry_msgs::msg::TransformStamped transform_stamped;
    geometry_msgs::msg::Pose current_robot_pose;
};

#endif