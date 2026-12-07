#include "tiago_the_explorer/behaviours/get_object_pose_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

using namespace std::chrono_literals;

GetObjectPoseBehaviour::GetObjectPoseBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf),
  node(params.nh),
  watched_objects({"bowl", "coke_can"})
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

    // Continuously capture object proxy poses as soon as StoreObjectPosesBehaviour broadcasts them during exploration
    this->cache_timer = this->node->create_wall_timer(
        250ms, std::bind(&GetObjectPoseBehaviour::cache_known_transforms, this));
}

PortsList GetObjectPoseBehaviour::providedPorts()
{
    return { InputPort<std::string>("object_name"),
             InputPort<std::string>("reference_frame", "map", "Frame in which the pose is expressed"),
             OutputPort<geometry_msgs::msg::PoseStamped>("goal_pose") };
}

void GetObjectPoseBehaviour::cache_known_transforms()
{
    if (!this->tf_buffer->_frameExists("map"))
    {
        return;
    }

    // Dynamically discover every object frame broadcast under "map" by StoreObjectPosesBehaviour
    // without hardcoding names or querying frames that don't exist yet (avoids TF2 stderr warnings).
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

geometry_msgs::msg::PoseStamped GetObjectPoseBehaviour::snap_to_valid_grid_pose(
    const geometry_msgs::msg::PoseStamped& raw_pose,
    const std::string& reference_frame)
{
    geometry_msgs::msg::PoseStamped adjusted = raw_pose;
    adjusted.header.frame_id = reference_frame;
    adjusted.header.stamp = rclcpp::Time(0, 0);

    nav_msgs::msg::OccupancyGrid::SharedPtr grid;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        grid = this->latest_costmap ? this->latest_costmap : this->latest_map;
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

        // Nav2's NavfnPlanner has allow_unknown=true, which is needed in open worlds without outer walls.
        // Treat unknown cells (-1) inside the grid bounds as traversable, while strictly rejecting
        // out-of-bounds cells and occupied / inflated obstacle cells (c > max_cost).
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

        const int border_margin = std::min(3, std::min(width, height) / 4); // ~0.15 m inside map border
        if (!is_cell_safe(raw_mx, raw_my, border_margin, 25, 3, 85))
        {
            struct Tier
            {
                int margin;
                int max_cost;
                int clearance;
                int max_nb_cost;
            };
            const Tier tiers[] = {
                { border_margin, 25, 3, 85 },
                { std::min(2, border_margin), 55, 1, 95 },
                { 1, 85, 0, 98 }
            };

            const int clamped_mx = std::clamp(raw_mx, 0, width - 1);
            const int clamped_my = std::clamp(raw_my, 0, height - 1);
            // Cap the search radius so a goal only shifts slightly out of table inflation or map borders
            // and never teleports across the room toward a different object.
            const double max_shift_m = 0.75;
            const int max_radius_cells = std::max(6, static_cast<int>(std::ceil(max_shift_m / res)));

            bool snapped = false;
            for (const auto& tier : tiers)
            {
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
                        const double dx = wx - raw_x;
                        const double dy = wy - raw_y;
                        const double dist = std::hypot(dx, dy);
                        // Slight preference for known free space (c == 0) over unknown (-1) at equal distance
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

    // Set arrival heading along the travel direction from the robot's current pose so Nav2's
    // DWB local planner doesn't get stuck rotating in place next to tables at the end of a leg.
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

NodeStatus GetObjectPoseBehaviour::tick()
{
    std::string object_name;
    if (!this->getInput("object_name", object_name) || object_name.empty())
    {
        RCLCPP_ERROR(this->node->get_logger(), "No object_name provided to GetObjectPoseBehaviour.");
        return NodeStatus::FAILURE;
    }

    {
        std::lock_guard<std::mutex> lock(this->mutex);
        if (std::find(this->watched_objects.begin(), this->watched_objects.end(), object_name) ==
            this->watched_objects.end())
        {
            this->watched_objects.push_back(object_name);
        }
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
        // Throttle retries if the KB had stale objects without stored TF poses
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
