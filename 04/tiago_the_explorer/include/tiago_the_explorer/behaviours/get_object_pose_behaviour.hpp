#ifndef GET_OBJECT_POSE_BEHAVIOUR_HPP
#define GET_OBJECT_POSE_BEHAVIOUR_HPP

#include <map>
#include <mutex>
#include <string>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

using namespace BT;

/**
 * A behaviour that retrieves an object's stored proxy pose from TF (caching poses
 * continuously during exploration) and snaps the navigation goal onto a safe,
 * in-bounds, low-cost cell of the SLAM/Nav2 occupancy grid.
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
    void cache_known_transforms();
    geometry_msgs::msg::PoseStamped snap_to_valid_grid_pose(
        const geometry_msgs::msg::PoseStamped& raw_pose,
        const std::string& reference_frame);

    rclcpp::Node::SharedPtr node;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub;
    rclcpp::TimerBase::SharedPtr cache_timer;

    std::mutex mutex;
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_costmap;
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map;
    std::map<std::string, geometry_msgs::msg::PoseStamped> cached_poses;
    std::vector<std::string> watched_objects;
};

#endif
