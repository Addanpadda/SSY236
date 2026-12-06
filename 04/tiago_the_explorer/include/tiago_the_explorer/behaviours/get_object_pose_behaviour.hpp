#ifndef GET_OBJECT_POSE_BEHAVIOUR_HPP
#define GET_OBJECT_POSE_BEHAVIOUR_HPP

#include <map>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>

#include <geometry_msgs/msg/pose_stamped.hpp>

using namespace BT;

/**
 * A behaviour that looks up an object's stored proxy pose from the TF tree
 * (published by StoreObjectPosesBehaviour) and caches it for subsequent patrol cycles.
 */
class GetObjectPoseBehaviour : public SyncActionNode
{
public:
    GetObjectPoseBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * object_name (std::string)
     *     * reference_frame (std::string, default "map")
     * - Output ports:
     *     * goal_pose (geometry_msgs::msg::PoseStamped)
     */
    static PortsList providedPorts();

    NodeStatus tick() override;
private:
    rclcpp::Node::SharedPtr node;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    std::map<std::string, geometry_msgs::msg::PoseStamped> cached_poses;
};

#endif

