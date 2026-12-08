#include "tiago_the_explorer/behaviours/get_object_pose_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

using namespace std::chrono_literals;

/**
 * Sets up the 30 s TF2 buffer, subscribes to /global_costmap/costmap and /map,
 * and starts a 250 ms timer to cache object transforms broadcast during exploration.
 */
GetObjectPoseBehaviour::GetObjectPoseBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf),
  node(params.nh)
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock(), tf2::durationFromSec(30.0));
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);

    const auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    this->costmap_sub = this->node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/global_costmap/costmap",
        map_qos,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(this->mutex);
            this->latest_costmap = msg;
        });

    this->map_sub = this->node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map",
        map_qos,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(this->mutex);
            this->latest_map = msg;
        });

    this->cache_timer = this->node->create_wall_timer(
        250ms, std::bind(&GetObjectPoseBehaviour::cache_known_transforms, this));
}

/**
 * Defines the object_name and reference_frame input ports and the goal_pose
 * output port for the Behaviour Tree.
 */
PortsList GetObjectPoseBehaviour::providedPorts()
{
    return { InputPort<std::string>("object_name"),
             InputPort<std::string>("reference_frame", "map", "Frame in which the pose is expressed"),
             OutputPort<geometry_msgs::msg::PoseStamped>("goal_pose") };
}

/**
 * Scans existing TF frames whose parent is "map" and caches each discovered
 * object's proxy pose without querying non-existent frames.
 */
void GetObjectPoseBehaviour::cache_known_transforms()
{
    if (!this->tf_buffer->_frameExists("map"))
    {
        return;
    }

    std::vector<std::string> all_frames;
    this->tf_buffer->_getFrameStrings(all_frames);

    for (const auto& frame : all_frames)
    {
        if (frame.empty() || frame == "map" || frame == "odom" ||
            frame == "base_link" || frame == "base_footprint" ||
            frame == "ground_plane" || frame == "tiago")
        {
            continue;
        }

        std::string parent;
        if (!this->tf_buffer->_getParent(frame, tf2::TimePointZero, parent) || parent != "map")
        {
            continue;
        }

        std::string errstr;
        if (!this->tf_buffer->canTransform("map", frame, tf2::TimePointZero, &errstr))
        {
            continue;
        }

        try
        {
            const auto t = this->tf_buffer->lookupTransform("map", frame, tf2::TimePointZero);
            geometry_msgs::msg::PoseStamped pose;
            pose.header.frame_id = "map";
            pose.header.stamp = rclcpp::Time(0, 0);
            pose.pose.position.x = t.transform.translation.x;
            pose.pose.position.y = t.transform.translation.y;
            pose.pose.position.z = 0.0;
            pose.pose.orientation = t.transform.rotation;

            std::lock_guard<std::mutex> lock(this->mutex);
            const bool is_new = (this->cached_poses.find(frame) == this->cached_poses.end());
            this->cached_poses[frame] = pose;
            if (is_new)
            {
                RCLCPP_INFO(this->node->get_logger(),
                            "Cached discovered object pose for '%s' at (%.2f, %.2f).",
                            frame.c_str(), pose.pose.position.x, pose.pose.position.y);
            }
        }
        catch (const tf2::TransformException&)
        {
        }
    }
}

/**
 * Ensures the navigation goal lies inside the costmap bounds and outside inflated
 * obstacle cells (within a 0.75 m local search radius), and aligns the goal yaw
 * with the robot's approach vector to avoid end-of-leg spinning near tables.
 */
geometry_msgs::msg::PoseStamped GetObjectPoseBehaviour::snap_to_valid_grid_pose(
    const geometry_msgs::msg::PoseStamped& raw_pose,
    const std::string& reference_frame)
{
    geometry_msgs::msg::PoseStamped adjusted = raw_pose;
    adjusted.header.frame_id = reference_frame;
    adjusted.header.stamp = rclcpp::Time(0, 0);

    // Clamp candidate patrol goals within the bounded arena and radial limit from start (0, 0)
    constexpr double kArenaSafeMinX = -2.70;
    constexpr double kArenaSafeMaxX = 5.10;
    constexpr double kArenaSafeMinY = -3.90;
    constexpr double kArenaSafeMaxY = 2.30;
    constexpr double kMaxDistFromStartM = 5.80;

    adjusted.pose.position.x = std::clamp(adjusted.pose.position.x, kArenaSafeMinX, kArenaSafeMaxX);
    adjusted.pose.position.y = std::clamp(adjusted.pose.position.y, kArenaSafeMinY, kArenaSafeMaxY);
    const double start_dist = std::hypot(adjusted.pose.position.x, adjusted.pose.position.y);
    if (start_dist > kMaxDistFromStartM)
    {
        const double scale = kMaxDistFromStartM / start_dist;
        adjusted.pose.position.x *= scale;
        adjusted.pose.position.y *= scale;
    }

    nav_msgs::msg::OccupancyGrid::SharedPtr grid;
    bool using_raw_map = false;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        if (this->latest_costmap)
        {
            grid = this->latest_costmap;
        }
        else
        {
            grid = this->latest_map;
            using_raw_map = (grid != nullptr);
        }
    }

    if (grid && grid->info.resolution > 0.0f && grid->info.width > 4 && grid->info.height > 4 &&
        grid->data.size() == static_cast<size_t>(grid->info.width) * static_cast<size_t>(grid->info.height))
    {
        const double res = static_cast<double>(grid->info.resolution);
        const int width = static_cast<int>(grid->info.width);
        const int height = static_cast<int>(grid->info.height);
        const double ox = grid->info.origin.position.x;
        const double oy = grid->info.origin.position.y;

        const double raw_x = raw_pose.pose.position.x;
        const double raw_y = raw_pose.pose.position.y;
        const int raw_mx = static_cast<int>(std::floor((raw_x - ox) / res));
        const int raw_my = static_cast<int>(std::floor((raw_y - oy) / res));

        auto cell_to_world = [&](int mx, int my) -> std::pair<double, double> {
            return { ox + (static_cast<double>(mx) + 0.5) * res,
                     oy + (static_cast<double>(my) + 0.5) * res };
        };

        auto is_cell_safe = [&](int mx, int my, int margin, int max_cost, int clearance_cells, int max_nb_cost) -> bool {
            if (mx < margin || mx >= width - margin || my < margin || my >= height - margin)
            {
                return false;
            }
            const int8_t c = grid->data[static_cast<size_t>(my * width + mx)];
            if (c > max_cost)
            {
                return false;
            }
            const int r2 = clearance_cells * clearance_cells;
            for (int dy = -clearance_cells; dy <= clearance_cells; ++dy)
            {
                for (int dx = -clearance_cells; dx <= clearance_cells; ++dx)
                {
                    if (dx * dx + dy * dy > r2)
                    {
                        continue;
                    }
                    const int nx = mx + dx;
                    const int ny = my + dy;
                    if (nx < 0 || nx >= width || ny < 0 || ny >= height)
                    {
                        return false;
                    }
                    const int8_t nc = grid->data[static_cast<size_t>(ny * width + nx)];
                    if (nc > max_nb_cost)
                    {
                        return false;
                    }
                }
            }
            return true;
        };

        const int border_margin = std::min(3, std::min(width, height) / 4);
        const int init_clearance = using_raw_map ? 11 : 3;
        const int init_nb_cost = using_raw_map ? 49 : 75;
        if (!is_cell_safe(raw_mx, raw_my, border_margin, 25, init_clearance, init_nb_cost))
        {
            struct Tier
            {
                int margin;
                int max_cost;
                int clearance;
                int max_nb_cost;
            };
            const Tier costmap_tiers[] = {
                { border_margin, 25, 3, 75 },
                { std::min(2, border_margin), 40, 2, 85 },
                { 1, 50, 1, 95 }
            };
            const Tier raw_map_tiers[] = {
                { border_margin, 25, 11, 49 },
                { std::min(2, border_margin), 25, 9, 49 },
                { 1, 49, 7, 65 }
            };
            const Tier* tiers = using_raw_map ? raw_map_tiers : costmap_tiers;

            const int clamped_mx = std::clamp(raw_mx, 0, width - 1);
            const int clamped_my = std::clamp(raw_my, 0, height - 1);
            const double max_shift_m = 0.95;
            const int max_radius_cells = std::max(6, static_cast<int>(std::ceil(max_shift_m / res)));

            bool snapped = false;
            for (size_t tier_idx = 0; tier_idx < 3; ++tier_idx)
            {
                const auto& tier = tiers[tier_idx];
                double best_score = std::numeric_limits<double>::infinity();
                int best_mx = -1;
                int best_my = -1;

                const int min_x = std::max(tier.margin, clamped_mx - max_radius_cells);
                const int max_x = std::min(width - 1 - tier.margin, clamped_mx + max_radius_cells);
                const int min_y = std::max(tier.margin, clamped_my - max_radius_cells);
                const int max_y = std::min(height - 1 - tier.margin, clamped_my + max_radius_cells);

                for (int my = min_y; my <= max_y; ++my)
                {
                    for (int mx = min_x; mx <= max_x; ++mx)
                    {
                        if (!is_cell_safe(mx, my, tier.margin, tier.max_cost, tier.clearance, tier.max_nb_cost))
                        {
                            continue;
                        }
                        const auto [wx, wy] = cell_to_world(mx, my);
                        const double dist = std::hypot(wx - raw_x, wy - raw_y);
                        const int8_t c = grid->data[static_cast<size_t>(my * width + mx)];
                        const double score = dist + ((c < 0) ? 0.08 : 0.0);
                        if (score < best_score)
                        {
                            best_score = score;
                            best_mx = mx;
                            best_my = my;
                        }
                    }
                }

                if (best_mx >= 0)
                {
                    const auto [sx, sy] = cell_to_world(best_mx, best_my);
                    RCLCPP_INFO(this->node->get_logger(),
                                "Snapped goal from (%.2f, %.2f) to valid occupancy-grid cell (%.2f, %.2f)",
                                raw_x, raw_y, sx, sy);
                    adjusted.pose.position.x = sx;
                    adjusted.pose.position.y = sy;
                    snapped = true;
                    break;
                }
            }

            if (!snapped)
            {
                const auto [cx, cy] = cell_to_world(
                    std::clamp(raw_mx, 1, width - 2),
                    std::clamp(raw_my, 1, height - 2));
                RCLCPP_WARN(this->node->get_logger(),
                            "Clamping goal (%.2f, %.2f) inside costmap bounds to (%.2f, %.2f).",
                            raw_x, raw_y, cx, cy);
                adjusted.pose.position.x = cx;
                adjusted.pose.position.y = cy;
            }
        }
    }

    try
    {
        const auto robot_tf = this->tf_buffer->lookupTransform(reference_frame, "base_link", tf2::TimePointZero);
        const double dx = adjusted.pose.position.x - robot_tf.transform.translation.x;
        const double dy = adjusted.pose.position.y - robot_tf.transform.translation.y;
        if (std::hypot(dx, dy) > 0.35)
        {
            const double yaw = std::atan2(dy, dx);
            adjusted.pose.orientation.x = 0.0;
            adjusted.pose.orientation.y = 0.0;
            adjusted.pose.orientation.z = std::sin(yaw * 0.5);
            adjusted.pose.orientation.w = std::cos(yaw * 0.5);
        }
    }
    catch (const tf2::TransformException&)
    {
    }

    return adjusted;
}

/**
 * Retrieves the requested object's proxy pose from TF (falling back to the cached
 * pose if TF is no longer publishing), adjusts it against the occupancy grid,
 * and outputs goal_pose.
 */
NodeStatus GetObjectPoseBehaviour::tick()
{
    std::string object_name;
    if (!this->getInput("object_name", object_name) || object_name.empty())
    {
        RCLCPP_ERROR(this->node->get_logger(), "No object_name provided to GetObjectPoseBehaviour.");
        return NodeStatus::FAILURE;
    }

    std::string reference_frame = "map";
    this->getInput("reference_frame", reference_frame);

    geometry_msgs::msg::PoseStamped raw_pose;
    bool have_pose = false;
    try
    {
        const geometry_msgs::msg::TransformStamped transform =
            this->tf_buffer->lookupTransform(reference_frame, object_name, tf2::TimePointZero);

        raw_pose.header.frame_id = reference_frame;
        raw_pose.pose.position.x = transform.transform.translation.x;
        raw_pose.pose.position.y = transform.transform.translation.y;
        raw_pose.pose.position.z = 0.0;
        raw_pose.pose.orientation = transform.transform.rotation;

        std::lock_guard<std::mutex> lock(this->mutex);
        this->cached_poses[object_name] = raw_pose;
        have_pose = true;
    }
    catch (const tf2::TransformException& ex)
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        const auto cached_it = this->cached_poses.find(object_name);
        if (cached_it != this->cached_poses.end())
        {
            RCLCPP_INFO(this->node->get_logger(),
                        "Using cached pose for object %s.", object_name.c_str());
            raw_pose = cached_it->second;
            have_pose = true;
        }
        else
        {
            RCLCPP_WARN(this->node->get_logger(),
                        "Could not look up pose for object %s in frame %s: %s",
                        object_name.c_str(), reference_frame.c_str(), ex.what());
        }
    }

    if (!have_pose)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        return NodeStatus::FAILURE;
    }

    const geometry_msgs::msg::PoseStamped goal_pose =
        this->snap_to_valid_grid_pose(raw_pose, reference_frame);

    RCLCPP_INFO(this->node->get_logger(),
                "Goal pose for %s in %s: (%.2f, %.2f)",
                object_name.c_str(), reference_frame.c_str(),
                goal_pose.pose.position.x, goal_pose.pose.position.y);

    this->setOutput("goal_pose", goal_pose);
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(GetObjectPoseBehaviour, "GetObjectPoseBehaviour");
