#include "tiago_the_explorer/behaviours/monitor_frontier_progress_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <cmath>
#include <limits>

namespace
{
double quaternion_to_yaw(const geometry_msgs::msg::Quaternion& q)
{
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

double shortest_angular_distance(double from, double to)
{
    return std::atan2(std::sin(to - from), std::cos(to - from));
}
}  // namespace

MonitorFrontierProgressBehaviour::MonitorFrontierProgressBehaviour(
    const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf),
  node(params.nh),
  has_tracked_goal(false),
  tracked_x(0.0),
  tracked_y(0.0),
  tracked_yaw(0.0),
  initial_distance_m(0.0),
  best_distance_m(std::numeric_limits<double>::infinity())
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock(), tf2::durationFromSec(30.0));
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);

    this->nav_action_client = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
        this->node, "/navigate_to_pose");
    this->stop_vel_pub = this->node->create_publisher<geometry_msgs::msg::Twist>(
        "/mobile_base_controller/cmd_vel_unstamped", 10);

    const auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    this->costmap_sub = this->node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/global_costmap/costmap",
        map_qos,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(this->mutex);
            this->latest_costmap = msg;
        });
}

PortsList MonitorFrontierProgressBehaviour::providedPorts()
{
    return {
        InputPort<geometry_msgs::msg::PoseStamped>("frontier_goal"),
        InputPort<double>("arrival_tolerance_m", 0.45, "Distance below which a frontier goal is considered reached"),
        InputPort<double>("goal_timeout_sec", 25.0, "Maximum time allowed for a single frontier goal")
    };
}

void MonitorFrontierProgressBehaviour::stop_navigation()
{
    if (this->nav_action_client && this->nav_action_client->action_server_is_ready())
    {
        this->nav_action_client->async_cancel_all_goals();
    }
    if (this->stop_vel_pub)
    {
        geometry_msgs::msg::Twist zero_twist;
        this->stop_vel_pub->publish(zero_twist);
    }
}

NodeStatus MonitorFrontierProgressBehaviour::tick()
{
    geometry_msgs::msg::PoseStamped goal;
    if (!this->getInput("frontier_goal", goal) || goal.header.frame_id.empty())
    {
        // No active frontier goal yet -> tell parent IfThenElse to select & send one
        return NodeStatus::FAILURE;
    }

    double arrival_tolerance_m = 0.45;
    double goal_timeout_sec = 25.0;
    this->getInput("arrival_tolerance_m", arrival_tolerance_m);
    this->getInput("goal_timeout_sec", goal_timeout_sec);

    geometry_msgs::msg::TransformStamped robot_tf;
    try
    {
        robot_tf = this->tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
    }
    catch (const tf2::TransformException&)
    {
        return NodeStatus::SUCCESS;
    }

    const double rx = robot_tf.transform.translation.x;
    const double ry = robot_tf.transform.translation.y;
    const double ryaw = quaternion_to_yaw(robot_tf.transform.rotation);

    const double gx = goal.pose.position.x;
    const double gy = goal.pose.position.y;
    const double gyaw = quaternion_to_yaw(goal.pose.orientation);
    const double dist = std::hypot(gx - rx, gy - ry);
    const double yaw_err = std::abs(shortest_angular_distance(ryaw, gyaw));

    const auto now = std::chrono::steady_clock::now();
    if (!this->has_tracked_goal ||
        std::hypot(gx - this->tracked_x, gy - this->tracked_y) > 0.05 ||
        std::abs(shortest_angular_distance(this->tracked_yaw, gyaw)) > 0.05)
    {
        this->has_tracked_goal = true;
        this->tracked_x = gx;
        this->tracked_y = gy;
        this->tracked_yaw = gyaw;
        this->initial_distance_m = dist;
        this->best_distance_m = dist;
        this->goal_start_time = now;
        this->last_progress_time = now;
    }

    const double elapsed = std::chrono::duration<double>(now - this->goal_start_time).count();

    // Check arrival (for local initial 360-sweep turns, also allow up to 4.5 s to align heading)
    const bool is_local_turn = (this->initial_distance_m < 0.65);
    if (dist < arrival_tolerance_m && (!is_local_turn || yaw_err < 0.40 || elapsed > 4.5))
    {
        RCLCPP_INFO(this->node->get_logger(),
                    "Reached frontier goal (%.2f, %.2f) (dist=%.2f m, yaw_err=%.2f rad).",
                    gx, gy, dist, yaw_err);
        this->has_tracked_goal = false;
        return NodeStatus::FAILURE;
    }

    // Abort early if the newly updated costmap reveals the frontier goal lies inside an obstacle
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        if (this->latest_costmap && this->latest_costmap->info.resolution > 0.0f)
        {
            const auto& cm = *this->latest_costmap;
            const double res = static_cast<double>(cm.info.resolution);
            const int w = static_cast<int>(cm.info.width);
            const int h = static_cast<int>(cm.info.height);
            const int mx = static_cast<int>(std::floor((gx - cm.info.origin.position.x) / res));
            const int my = static_cast<int>(std::floor((gy - cm.info.origin.position.y) / res));
            if (mx >= 0 && mx < w && my >= 0 && my < h)
            {
                const int8_t c = cm.data[static_cast<size_t>(my * w + mx)];
                if (c > 65)
                {
                    RCLCPP_INFO(this->node->get_logger(),
                                "Frontier goal (%.2f, %.2f) is now in high-cost cell (%d); selecting new frontier.",
                                gx, gy, static_cast<int>(c));
                    this->stop_navigation();
                    this->has_tracked_goal = false;
                    return NodeStatus::FAILURE;
                }
            }
        }
    }

    if (dist + 0.05 < this->best_distance_m)
    {
        this->best_distance_m = dist;
        this->last_progress_time = now;
    }

    const double since_progress = std::chrono::duration<double>(now - this->last_progress_time).count();
    if (elapsed > goal_timeout_sec || (!is_local_turn && since_progress > 8.0))
    {
        RCLCPP_INFO(this->node->get_logger(),
                    "Frontier goal (%.2f, %.2f) stalled/timed out (elapsed=%.1f s, dist=%.2f m); advancing to next frontier.",
                    gx, gy, elapsed, dist);
        this->stop_navigation();
        this->has_tracked_goal = false;
        return NodeStatus::FAILURE;
    }

    // Still making safe progress toward current frontier goal
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(MonitorFrontierProgressBehaviour, "MonitorFrontierProgressBehaviour");
