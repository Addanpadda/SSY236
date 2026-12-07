#include "tiago_the_explorer/behaviours/select_frontier_goal_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <thread>

using namespace std::chrono_literals;

namespace
{
struct FrontierCandidate
{
    double x;
    double y;
    double yaw;
    double score;
    std::string kind;
};
}  // namespace

SelectFrontierGoalBehaviour::SelectFrontierGoalBehaviour(
    const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf),
  node(params.nh),
  initialized(false),
  min_x(-2.2),
  max_x(4.8),
  min_y(-3.8),
  max_y(2.2),
  initial_radius_m(2.0),
  expansion_step_m(1.5),
  current_radius_m(2.0),
  max_zone_radius_m(6.0),
  max_frontier_goals(30),
  max_exploration_time_sec(300.0),
  origin_x(0.0),
  origin_y(0.0),
  sweep_stage(0),
  goals_sent(0),
  cov_res(0.25),
  cov_w(0),
  cov_h(0)
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock(), tf2::durationFromSec(30.0));
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);

    const auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    this->map_sub = this->node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map",
        map_qos,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(this->mutex);
            this->latest_map = msg;
        });

    this->costmap_sub = this->node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/global_costmap/costmap",
        map_qos,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(this->mutex);
            this->latest_costmap = msg;
        });

    this->coverage_timer = this->node->create_wall_timer(
        250ms, std::bind(&SelectFrontierGoalBehaviour::update_visited_coverage, this));
}

PortsList SelectFrontierGoalBehaviour::providedPorts()
{
    return {
        InputPort<std::vector<tiago_the_explorer::msg::Object>>("latest_objects"),
        InputPort<double>("min_x", -2.2, "Hard minimum X of exploration zone (map frame)"),
        InputPort<double>("max_x", 4.8, "Hard maximum X of exploration zone (map frame)"),
        InputPort<double>("min_y", -3.8, "Hard minimum Y of exploration zone (map frame)"),
        InputPort<double>("max_y", 2.2, "Hard maximum Y of exploration zone (map frame)"),
        InputPort<double>("initial_radius_m", 2.0, "Initial exploration radius around start pose"),
        InputPort<double>("expansion_step_m", 1.5, "Iterative radius increment when local frontiers finish"),
        InputPort<int>("max_frontier_goals", 30, "Hard cap on total frontier goals sent"),
        InputPort<double>("max_exploration_time_sec", 300.0, "Hard cap on exploration duration in seconds"),
        OutputPort<geometry_msgs::msg::PoseStamped>("frontier_goal"),
        OutputPort<bool>("exploration_exhausted")
    };
}

void SelectFrontierGoalBehaviour::update_visited_coverage()
{
    std::lock_guard<std::mutex> lock(this->mutex);
    if (!this->initialized || this->cov_w <= 0 || this->cov_h <= 0)
    {
        return;
    }

    if (!this->tf_buffer->_frameExists("map") || !this->tf_buffer->_frameExists("base_link"))
    {
        return;
    }

    std::string errstr;
    if (!this->tf_buffer->canTransform("map", "base_link", tf2::TimePointZero, &errstr))
    {
        return;
    }

    try
    {
        const auto t = this->tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
        const double rx = t.transform.translation.x;
        const double ry = t.transform.translation.y;

        // Mark everything within 1.05 m of the robot's path as inspected by CheckObjectNearbyBehaviour
        const double mark_radius = 1.05;
        const int r_cells = static_cast<int>(std::ceil(mark_radius / this->cov_res));
        const int cx = static_cast<int>(std::floor((rx - this->min_x) / this->cov_res));
        const int cy = static_cast<int>(std::floor((ry - this->min_y) / this->cov_res));

        for (int dy = -r_cells; dy <= r_cells; ++dy)
        {
            for (int dx = -r_cells; dx <= r_cells; ++dx)
            {
                const int gx = cx + dx;
                const int gy = cy + dy;
                if (gx < 0 || gx >= this->cov_w || gy < 0 || gy >= this->cov_h)
                {
                    continue;
                }
                const double wx = this->min_x + (static_cast<double>(gx) + 0.5) * this->cov_res;
                const double wy = this->min_y + (static_cast<double>(gy) + 0.5) * this->cov_res;
                if (std::hypot(wx - rx, wy - ry) <= mark_radius)
                {
                    this->visited_grid[static_cast<size_t>(gy * this->cov_w + gx)] = 1;
                }
            }
        }
    }
    catch (const tf2::TransformException&)
    {
    }
}

bool SelectFrontierGoalBehaviour::is_area_visited(double wx, double wy) const
{
    if (this->cov_w <= 0 || this->cov_h <= 0)
    {
        return false;
    }
    const int gx = static_cast<int>(std::floor((wx - this->min_x) / this->cov_res));
    const int gy = static_cast<int>(std::floor((wy - this->min_y) / this->cov_res));
    if (gx < 0 || gx >= this->cov_w || gy < 0 || gy >= this->cov_h)
    {
        return true;
    }
    return this->visited_grid[static_cast<size_t>(gy * this->cov_w + gx)] != 0;
}

bool SelectFrontierGoalBehaviour::is_near_previous_goals(double wx, double wy, double min_sep_m) const
{
    for (const auto& prev : this->attempted_goals)
    {
        if (std::hypot(wx - prev.first, wy - prev.second) < min_sep_m)
        {
            return true;
        }
    }
    return false;
}

bool SelectFrontierGoalBehaviour::is_pose_collision_free(
    double wx,
    double wy,
    const nav_msgs::msg::OccupancyGrid::SharedPtr& costmap,
    const std::vector<tiago_the_explorer::msg::Object>& objects,
    int max_center_cost,
    int clearance_cells,
    int max_neighbor_cost) const
{
    // 1. Hard exploration zone limit check
    if (wx < this->min_x || wx > this->max_x || wy < this->min_y || wy > this->max_y)
    {
        return false;
    }

    // 2. Costmap bounds & obstacle-inflation check (unknown -1 is allowed inside bounds, matching allow_unknown=true)
    if (!costmap || costmap->info.resolution <= 0.0f || costmap->info.width <= 6 || costmap->info.height <= 6)
    {
        return false;
    }

    const double res = static_cast<double>(costmap->info.resolution);
    const int width = static_cast<int>(costmap->info.width);
    const int height = static_cast<int>(costmap->info.height);
    const double ox = costmap->info.origin.position.x;
    const double oy = costmap->info.origin.position.y;

    const int mx = static_cast<int>(std::floor((wx - ox) / res));
    const int my = static_cast<int>(std::floor((wy - oy) / res));
    const int border_margin = std::min(3, std::min(width, height) / 4);
    if (mx < border_margin || mx >= width - border_margin ||
        my < border_margin || my >= height - border_margin)
    {
        return false;
    }

    const int8_t center_cost = costmap->data[static_cast<size_t>(my * width + mx)];
    if (center_cost > max_center_cost)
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
            if (costmap->data[static_cast<size_t>(ny * width + nx)] > max_neighbor_cost)
            {
                return false;
            }
        }
    }

    // 3. 3D overhanging-obstacle guard (prevents placing goals under tabletops that sit above the 2D laser plane)
    const double robot_safety_margin = 0.36;
    for (const auto& obj : objects)
    {
        if (obj.name == "ground_plane" || obj.name == "tiago")
        {
            continue;
        }
        const double sx = obj.bbox.size.x;
        const double sy = obj.bbox.size.y;
        if (!std::isfinite(sx) || !std::isfinite(sy) || sx <= 0.01 || sy <= 0.01)
        {
            continue;
        }
        const double cx = obj.bbox.center.position.x;
        const double cy = obj.bbox.center.position.y;
        if (std::abs(wx - cx) < (0.5 * sx + robot_safety_margin) &&
            std::abs(wy - cy) < (0.5 * sy + robot_safety_margin))
        {
            return false;
        }
    }

    return true;
}

NodeStatus SelectFrontierGoalBehaviour::tick()
{
    std::vector<tiago_the_explorer::msg::Object> latest_objects;
    this->getInput("latest_objects", latest_objects);

    geometry_msgs::msg::TransformStamped robot_tf;
    try
    {
        robot_tf = this->tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_INFO_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 2000,
                             "Waiting for SLAM map->base_link transform before selecting frontier: %s",
                             ex.what());
        this->setOutput("exploration_exhausted", false);
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        return NodeStatus::FAILURE;
    }

    const double rx = robot_tf.transform.translation.x;
    const double ry = robot_tf.transform.translation.y;

    nav_msgs::msg::OccupancyGrid::SharedPtr map_grid;
    nav_msgs::msg::OccupancyGrid::SharedPtr costmap_grid;
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        if (!this->initialized)
        {
            this->getInput("min_x", this->min_x);
            this->getInput("max_x", this->max_x);
            this->getInput("min_y", this->min_y);
            this->getInput("max_y", this->max_y);
            this->getInput("initial_radius_m", this->initial_radius_m);
            this->getInput("expansion_step_m", this->expansion_step_m);
            this->getInput("max_frontier_goals", this->max_frontier_goals);
            this->getInput("max_exploration_time_sec", this->max_exploration_time_sec);

            this->origin_x = rx;
            this->origin_y = ry;
            this->current_radius_m = this->initial_radius_m;

            const double corner1 = std::hypot(this->min_x - this->origin_x, this->min_y - this->origin_y);
            const double corner2 = std::hypot(this->min_x - this->origin_x, this->max_y - this->origin_y);
            const double corner3 = std::hypot(this->max_x - this->origin_x, this->min_y - this->origin_y);
            const double corner4 = std::hypot(this->max_x - this->origin_x, this->max_y - this->origin_y);
            this->max_zone_radius_m = std::max({corner1, corner2, corner3, corner4}) + 0.5;

            this->cov_w = std::max(1, static_cast<int>(std::ceil((this->max_x - this->min_x) / this->cov_res)));
            this->cov_h = std::max(1, static_cast<int>(std::ceil((this->max_y - this->min_y) / this->cov_res)));
            this->visited_grid.assign(static_cast<size_t>(this->cov_w * this->cov_h), 0);

            this->start_time = std::chrono::steady_clock::now();
            this->initialized = true;

            RCLCPP_INFO(this->node->get_logger(),
                        "Initialized bounded frontier exploration: zone [%.1f, %.1f] x [%.1f, %.1f], initial radius %.1f m (max %d goals, %.0f s).",
                        this->min_x, this->max_x, this->min_y, this->max_y,
                        this->current_radius_m, this->max_frontier_goals, this->max_exploration_time_sec);
        }

        map_grid = this->latest_map;
        costmap_grid = this->latest_costmap ? this->latest_costmap : this->latest_map;
    }

    this->update_visited_coverage();

    // Check hard process termination limits so exploration never becomes infinite
    const double elapsed_sec = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - this->start_time).count();
    if (this->goals_sent >= this->max_frontier_goals || elapsed_sec >= this->max_exploration_time_sec)
    {
        RCLCPP_WARN(this->node->get_logger(),
                    "Reached hard exploration limit (%d/%d goals, %.1f/%.1f s). Finishing exploration.",
                    this->goals_sent, this->max_frontier_goals, elapsed_sec, this->max_exploration_time_sec);
        this->setOutput("exploration_exhausted", true);
        return NodeStatus::FAILURE;
    }

    if (!map_grid || !costmap_grid || map_grid->info.width < 5 || map_grid->info.height < 5)
    {
        RCLCPP_INFO_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 2000,
                             "Waiting for initial SLAM occupancy grid /map...");
        this->setOutput("exploration_exhausted", false);
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        return NodeStatus::FAILURE;
    }

    auto publish_choice = [&](double gx, double gy, double gyaw, const std::string& label) -> NodeStatus {
        {
            std::lock_guard<std::mutex> lock(this->mutex);
            this->attempted_goals.emplace_back(gx, gy);
            this->goals_sent++;
        }

        geometry_msgs::msg::PoseStamped goal;
        goal.header.frame_id = "map";
        goal.header.stamp = rclcpp::Time(0, 0);
        goal.pose.position.x = gx;
        goal.pose.position.y = gy;
        goal.pose.position.z = 0.0;
        goal.pose.orientation.x = 0.0;
        goal.pose.orientation.y = 0.0;
        goal.pose.orientation.z = std::sin(gyaw * 0.5);
        goal.pose.orientation.w = std::cos(gyaw * 0.5);

        RCLCPP_INFO(this->node->get_logger(),
                    "[Frontier %d/%d | radius %.1f m | %s] Moving to (%.2f, %.2f), yaw=%.2f rad",
                    this->goals_sent, this->max_frontier_goals, this->current_radius_m,
                    label.c_str(), gx, gy, gyaw);

        this->setOutput("frontier_goal", goal);
        this->setOutput("exploration_exhausted", false);
        return NodeStatus::SUCCESS;
    };

    // Stage 0: Perform two short local turn-and-step sweeps around spawn so TIAGo's front laser
    // (/scan_front_raw) initializes SLAM's occupancy grid across all 4 quadrants (including behind spawn).
    while (this->sweep_stage < 2)
    {
        const double angle = (this->sweep_stage == 0) ? 2.15 : -2.15;
        this->sweep_stage++;
        for (double dist : {0.55, 0.35, 0.18, 0.0})
        {
            const double sx = this->origin_x + dist * std::cos(angle);
            const double sy = this->origin_y + dist * std::sin(angle);
            if (this->is_pose_collision_free(sx, sy, costmap_grid, latest_objects, 25, 2, 85))
            {
                return publish_choice(sx, sy, angle, "initial-360-sweep");
            }
        }
    }

    // Iteratively search for frontiers inside the active radius, expanding outward up to the hard zone limit
    const double m_res = static_cast<double>(map_grid->info.resolution);
    const int m_w = static_cast<int>(map_grid->info.width);
    const int m_h = static_cast<int>(map_grid->info.height);
    const double m_ox = map_grid->info.origin.position.x;
    const double m_oy = map_grid->info.origin.position.y;

    while (true)
    {
        std::vector<FrontierCandidate> candidates;

        // ------------------------------------------------------------------
        // 1. Obstacle-inspection frontiers: occupied SLAM cells inside the
        //    active zone that have not yet been approached within perception range.
        // ------------------------------------------------------------------
        std::vector<std::pair<double, double>> unvisited_obstacles;
        for (int my = 0; my < m_h; ++my)
        {
            for (int mx = 0; mx < m_w; ++mx)
            {
                const int8_t val = map_grid->data[static_cast<size_t>(my * m_w + mx)];
                if (val < 65)
                {
                    continue;
                }
                const double wx = m_ox + (static_cast<double>(mx) + 0.5) * m_res;
                const double wy = m_oy + (static_cast<double>(my) + 0.5) * m_res;
                if (wx < this->min_x || wx > this->max_x || wy < this->min_y || wy > this->max_y)
                {
                    continue;
                }
                if (std::hypot(wx - this->origin_x, wy - this->origin_y) > this->current_radius_m + 0.35)
                {
                    continue;
                }
                if (this->is_area_visited(wx, wy))
                {
                    continue;
                }

                bool clustered = false;
                for (const auto& existing : unvisited_obstacles)
                {
                    if (std::hypot(wx - existing.first, wy - existing.second) < 0.70)
                    {
                        clustered = true;
                        break;
                    }
                }
                if (!clustered)
                {
                    unvisited_obstacles.emplace_back(wx, wy);
                }
            }
        }

        for (const auto& obs : unvisited_obstacles)
        {
            for (double standoff : {0.88, 1.08, 0.75})
            {
                bool added_for_obs = false;
                for (int k = 0; k < 12; ++k)
                {
                    const double ang = (2.0 * M_PI * static_cast<double>(k)) / 12.0;
                    const double gx = obs.first + standoff * std::cos(ang);
                    const double gy = obs.second + standoff * std::sin(ang);
                    if (this->is_near_previous_goals(gx, gy, 0.60))
                    {
                        continue;
                    }
                    if (!this->is_pose_collision_free(gx, gy, costmap_grid, latest_objects, 25, 3, 85))
                    {
                        continue;
                    }
                    const double yaw_to_obs = std::atan2(obs.second - gy, obs.first - gx);
                    const double travel_dist = std::hypot(gx - rx, gy - ry);
                    const double score = 12.0 - 0.65 * travel_dist;
                    candidates.push_back({gx, gy, yaw_to_obs, score, "obstacle-frontier"});
                    added_for_obs = true;
                }
                if (added_for_obs)
                {
                    break;
                }
            }
        }

        // ------------------------------------------------------------------
        // 2. Classic occupancy-grid free/unknown boundary frontiers:
        //    explored free cells (0) adjacent to unknown (-1) cells or map edge.
        // ------------------------------------------------------------------
        std::vector<uint8_t> is_frontier(static_cast<size_t>(m_w * m_h), 0);
        for (int my = 1; my < m_h - 1; ++my)
        {
            for (int mx = 1; mx < m_w - 1; ++mx)
            {
                if (map_grid->data[static_cast<size_t>(my * m_w + mx)] != 0)
                {
                    continue;
                }
                const double wx = m_ox + (static_cast<double>(mx) + 0.5) * m_res;
                const double wy = m_oy + (static_cast<double>(my) + 0.5) * m_res;
                if (wx < this->min_x || wx > this->max_x || wy < this->min_y || wy > this->max_y)
                {
                    continue;
                }
                if (std::hypot(wx - this->origin_x, wy - this->origin_y) > this->current_radius_m)
                {
                    continue;
                }
                if (this->is_area_visited(wx, wy))
                {
                    continue;
                }

                bool borders_unknown = (mx == 1 || mx == m_w - 2 || my == 1 || my == m_h - 2);
                for (int dy = -1; dy <= 1 && !borders_unknown; ++dy)
                {
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        if (map_grid->data[static_cast<size_t>((my + dy) * m_w + (mx + dx))] == -1)
                        {
                            borders_unknown = true;
                            break;
                        }
                    }
                }
                if (borders_unknown)
                {
                    is_frontier[static_cast<size_t>(my * m_w + mx)] = 1;
                }
            }
        }

        std::vector<uint8_t> seen(static_cast<size_t>(m_w * m_h), 0);
        for (int my = 1; my < m_h - 1; ++my)
        {
            for (int mx = 1; mx < m_w - 1; ++mx)
            {
                const size_t idx = static_cast<size_t>(my * m_w + mx);
                if (!is_frontier[idx] || seen[idx])
                {
                    continue;
                }

                std::vector<std::pair<int, int>> cluster;
                std::queue<std::pair<int, int>> q;
                q.emplace(mx, my);
                seen[idx] = 1;

                while (!q.empty())
                {
                    const auto [cx, cy] = q.front();
                    q.pop();
                    cluster.emplace_back(cx, cy);

                    for (int dy = -1; dy <= 1; ++dy)
                    {
                        for (int dx = -1; dx <= 1; ++dx)
                        {
                            const int nx = cx + dx;
                            const int ny = cy + dy;
                            if (nx < 1 || nx >= m_w - 1 || ny < 1 || ny >= m_h - 1)
                            {
                                continue;
                            }
                            const size_t nidx = static_cast<size_t>(ny * m_w + nx);
                            if (is_frontier[nidx] && !seen[nidx])
                            {
                                seen[nidx] = 1;
                                q.emplace(nx, ny);
                            }
                        }
                    }
                }

                if (cluster.size() < 4)
                {
                    continue;
                }

                double sum_x = 0.0;
                double sum_y = 0.0;
                for (const auto& cell : cluster)
                {
                    sum_x += m_ox + (static_cast<double>(cell.first) + 0.5) * m_res;
                    sum_y += m_oy + (static_cast<double>(cell.second) + 0.5) * m_res;
                }
                const double mean_x = sum_x / static_cast<double>(cluster.size());
                const double mean_y = sum_y / static_cast<double>(cluster.size());

                double best_d = std::numeric_limits<double>::infinity();
                double best_wx = mean_x;
                double best_wy = mean_y;
                bool found_safe = false;
                for (const auto& cell : cluster)
                {
                    const double wx = m_ox + (static_cast<double>(cell.first) + 0.5) * m_res;
                    const double wy = m_oy + (static_cast<double>(cell.second) + 0.5) * m_res;
                    if (this->is_near_previous_goals(wx, wy, 0.65))
                    {
                        continue;
                    }
                    if (!this->is_pose_collision_free(wx, wy, costmap_grid, latest_objects, 22, 4, 80))
                    {
                        continue;
                    }
                    const double d = std::hypot(wx - mean_x, wy - mean_y);
                    if (d < best_d)
                    {
                        best_d = d;
                        best_wx = wx;
                        best_wy = wy;
                        found_safe = true;
                    }
                }

                if (found_safe)
                {
                    const double travel_dist = std::hypot(best_wx - rx, best_wy - ry);
                    const double outward_yaw = std::atan2(best_wy - this->origin_y, best_wx - this->origin_x);
                    const double size_bonus = std::min(4.0, 0.12 * static_cast<double>(cluster.size()));
                    const double score = 6.0 + size_bonus - 0.60 * travel_dist;
                    candidates.push_back({best_wx, best_wy, outward_yaw, score, "grid-frontier"});
                }
            }
        }

        // ------------------------------------------------------------------
        // 3. Coverage-boundary frontiers inside costmap bounds (handles open
        //    wall-less sectors where SLAM leaves empty floor cells as -1).
        // ------------------------------------------------------------------
        if (candidates.empty())
        {
            for (int gy = 1; gy < this->cov_h - 1; ++gy)
            {
                for (int gx = 1; gx < this->cov_w - 1; ++gx)
                {
                    if (this->visited_grid[static_cast<size_t>(gy * this->cov_w + gx)] != 0)
                    {
                        continue;
                    }

                    // Must lie on the frontier boundary of the visited region
                    bool touches_visited = false;
                    for (int dy = -1; dy <= 1 && !touches_visited; ++dy)
                    {
                        for (int dx = -1; dx <= 1; ++dx)
                        {
                            if (this->visited_grid[static_cast<size_t>((gy + dy) * this->cov_w + (gx + dx))] != 0)
                            {
                                touches_visited = true;
                                break;
                            }
                        }
                    }
                    if (!touches_visited)
                    {
                        continue;
                    }

                    const double wx = this->min_x + (static_cast<double>(gx) + 0.5) * this->cov_res;
                    const double wy = this->min_y + (static_cast<double>(gy) + 0.5) * this->cov_res;
                    if (std::hypot(wx - this->origin_x, wy - this->origin_y) > this->current_radius_m)
                    {
                        continue;
                    }
                    if (this->is_near_previous_goals(wx, wy, 1.05))
                    {
                        continue;
                    }
                    if (!this->is_pose_collision_free(wx, wy, costmap_grid, latest_objects, 20, 4, 80))
                    {
                        continue;
                    }

                    const double travel_dist = std::hypot(wx - rx, wy - ry);
                    const double outward_yaw = std::atan2(wy - ry, wx - rx);
                    const double score = 4.0 - 0.55 * travel_dist;
                    candidates.push_back({wx, wy, outward_yaw, score, "zone-frontier"});
                }
            }
        }

        if (!candidates.empty())
        {
            const auto best_it = std::max_element(
                candidates.begin(), candidates.end(),
                [](const FrontierCandidate& a, const FrontierCandidate& b) {
                    return a.score < b.score;
                });
            return publish_choice(best_it->x, best_it->y, best_it->yaw, best_it->kind);
        }

        // No frontiers remain inside current_radius_m -> expand iteratively up to hard zone limit
        if (this->current_radius_m < this->max_zone_radius_m)
        {
            this->current_radius_m = std::min(
                this->max_zone_radius_m, this->current_radius_m + this->expansion_step_m);
            RCLCPP_INFO(this->node->get_logger(),
                        "Iteratively expanding exploration radius to %.2f m (hard zone [%.1f, %.1f] x [%.1f, %.1f]).",
                        this->current_radius_m, this->min_x, this->max_x, this->min_y, this->max_y);
            continue;
        }

        break;
    }

    RCLCPP_INFO(this->node->get_logger(),
                "All reachable frontiers within hard zone [%.1f, %.1f] x [%.1f, %.1f] explored (%d goals). Switching to patrolling.",
                this->min_x, this->max_x, this->min_y, this->max_y, this->goals_sent);
    this->setOutput("exploration_exhausted", true);
    return NodeStatus::FAILURE;
}

CreateRosNodePlugin(SelectFrontierGoalBehaviour, "SelectFrontierGoalBehaviour");
