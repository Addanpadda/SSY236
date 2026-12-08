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
 * Retrieves an object's stored proxy pose from TF (caching poses continuously
 * during exploration) and adjusts the goal pose onto a valid, collision-free
 * cell within the SLAM/Nav2 occupancy grid bounds.
 */
class GetObjectPoseBehaviour : public SyncActionNode
{
public:
    /**
     * Initialises the TF2 listener, occupancy-grid/costmap subscribers, and the
     * periodic background timer that caches object transforms during exploration.
     */
    GetObjectPoseBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Declares the input ports (object_name, reference_frame) and output port
     * (goal_pose) exposed to the Behaviour Tree XML.
     */
    static PortsList providedPorts();

    /**
     * Looks up the target object's proxy pose from TF (or the local cache), snaps
     * it to a valid occupancy-grid cell, and writes goal_pose to the blackboard.
     */
    NodeStatus tick() override;

private:
    /**
     * Periodically inspects active "map -> <object>" TF frames and caches their
     * latest poses so they remain available after exploration finishes.
     */
    void cache_known_transforms();

    /**
     * Validates raw_pose against the latest costmap/map occupancy grid and snaps
     * it to a nearby in-bounds, low-cost cell facing along the approach direction.
     */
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
};

#endif
