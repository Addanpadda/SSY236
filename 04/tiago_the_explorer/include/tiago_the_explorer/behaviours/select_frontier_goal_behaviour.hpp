#ifndef SELECT_FRONTIER_GOAL_BEHAVIOUR_HPP
#define SELECT_FRONTIER_GOAL_BEHAVIOUR_HPP

#include <chrono>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include "tiago_the_explorer/msg/object.hpp"

using namespace BT;

/**
 * Selects autonomous exploration goals at the frontier (boundary between explored
 * and unknown space) while iteratively expanding the active search radius up to a
 * hard bounding-box limit [min_x, max_x] x [min_y, max_y] and hard goal/time caps
 * so exploration cannot become an infinite process in wall-less worlds.
 */
class SelectFrontierGoalBehaviour : public SyncActionNode
{
public:
    SelectFrontierGoalBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    static PortsList providedPorts();

    NodeStatus tick() override;

private:
    void update_visited_coverage();

    bool is_pose_collision_free(
        double wx,
        double wy,
        const nav_msgs::msg::OccupancyGrid::SharedPtr& costmap,
        const std::vector<tiago_the_explorer::msg::Object>& objects,
        int max_center_cost,
        int clearance_cells,
        int max_neighbor_cost) const;

    bool is_near_previous_goals(double wx, double wy, double min_sep_m) const;
    bool is_area_visited(double wx, double wy) const;

    rclcpp::Node::SharedPtr node;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub;
    rclcpp::TimerBase::SharedPtr coverage_timer;

    mutable std::mutex mutex;
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map;
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_costmap;

    bool initialized;
    double min_x;
    double max_x;
    double min_y;
    double max_y;
    double initial_radius_m;
    double expansion_step_m;
    double current_radius_m;
    double max_zone_radius_m;
    int max_frontier_goals;
    double max_exploration_time_sec;

    double origin_x;
    double origin_y;
    int sweep_stage;
    int goals_sent;
    std::chrono::steady_clock::time_point start_time;

    double cov_res;
    int cov_w;
    int cov_h;
    std::vector<uint8_t> visited_grid;
    std::vector<std::pair<double, double>> attempted_goals;
};

#endif
