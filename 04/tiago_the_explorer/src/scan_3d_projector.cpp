#include <gazebo_msgs/msg/model_states.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace
{

struct ObstacleAABB2D
{
    std::string id;
    double xmin;
    double xmax;
    double ymin;
    double ymax;
};

struct ArenaBounds2D
{
    double min_x;
    double max_x;
    double min_y;
    double max_y;
};

/**
 * Converts a geometry_msgs Pose into a tf2::Transform.
 */
tf2::Transform pose_to_tf(const geometry_msgs::msg::Pose& pose)
{
    tf2::Transform tf;
    tf.setOrigin(tf2::Vector3(pose.position.x, pose.position.y, pose.position.z));
    tf2::Quaternion q(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
    if (q.length2() < 1e-12)
    {
        q.setRPY(0.0, 0.0, 0.0);
    }
    else
    {
        q.normalize();
    }
    tf.setRotation(q);
    return tf;
}

/**
 * Converts a geometry_msgs Transform into a tf2::Transform.
 */
tf2::Transform msg_to_tf(const geometry_msgs::msg::Transform& t)
{
    tf2::Transform tf;
    tf.setOrigin(tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
    tf2::Quaternion q(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w);
    if (q.length2() < 1e-12)
    {
        q.setRPY(0.0, 0.0, 0.0);
    }
    else
    {
        q.normalize();
    }
    tf.setRotation(q);
    return tf;
}

/**
 * Computes the distance from an interior point to the virtual arena perimeter
 * walls along a 3D sensor ray so SLAM and Nav2 receive a clean bounded room.
 */
double raycast_arena_perimeter(
    const tf2::Vector3& origin_w,
    const tf2::Vector3& dir_w,
    double range_min,
    double range_max,
    const ArenaBounds2D& arena)
{
    const double ox = origin_w.x();
    const double oy = origin_w.y();
    if (ox <= arena.min_x || ox >= arena.max_x || oy <= arena.min_y || oy >= arena.max_y)
    {
        return std::numeric_limits<double>::infinity();
    }

    const double xy_norm = std::hypot(dir_w.x(), dir_w.y());
    if (xy_norm < 1e-6)
    {
        return std::numeric_limits<double>::infinity();
    }

    const double dx = dir_w.x() / xy_norm;
    const double dy = dir_w.y() / xy_norm;

    double best_xy = std::numeric_limits<double>::infinity();
    if (dx > 1e-9)
    {
        best_xy = std::min(best_xy, (arena.max_x - ox) / dx);
    }
    else if (dx < -1e-9)
    {
        best_xy = std::min(best_xy, (arena.min_x - ox) / dx);
    }

    if (dy > 1e-9)
    {
        best_xy = std::min(best_xy, (arena.max_y - oy) / dy);
    }
    else if (dy < -1e-9)
    {
        best_xy = std::min(best_xy, (arena.min_y - oy) / dy);
    }

    if (!std::isfinite(best_xy) || best_xy <= 0.0)
    {
        return std::numeric_limits<double>::infinity();
    }

    const double ray_dist = best_xy / xy_norm;
    if (ray_dist >= range_min && ray_dist <= range_max)
    {
        return ray_dist;
    }
    return std::numeric_limits<double>::infinity();
}

/**
 * Computes the closest ray-AABB intersection distance along a 3D sensor ray
 * projected onto the horizontal XY plane across all active 3D obstacle footprints
 * and the virtual arena perimeter walls.
 */
double raycast_scene_3d(
    const tf2::Vector3& origin_w,
    const tf2::Vector3& dir_w,
    double range_min,
    double range_max,
    const std::vector<ObstacleAABB2D>& boxes,
    const ArenaBounds2D& arena)
{
    const double xy_norm = std::hypot(dir_w.x(), dir_w.y());
    if (xy_norm < 1e-6)
    {
        return std::numeric_limits<double>::infinity();
    }

    const double ox = origin_w.x();
    const double oy = origin_w.y();
    const double dx = dir_w.x() / xy_norm;
    const double dy = dir_w.y() / xy_norm;
    const double max_xy_dist = range_max * xy_norm;

    double best_ray_dist = raycast_arena_perimeter(origin_w, dir_w, range_min, range_max, arena);

    for (const auto& box : boxes)
    {
        double tmin = 0.0;
        double tmax = max_xy_dist;

        if (std::abs(dx) < 1e-9)
        {
            if (ox < box.xmin || ox > box.xmax)
            {
                continue;
            }
        }
        else
        {
            double t1 = (box.xmin - ox) / dx;
            double t2 = (box.xmax - ox) / dx;
            if (t1 > t2)
            {
                std::swap(t1, t2);
            }
            tmin = std::max(tmin, t1);
            tmax = std::min(tmax, t2);
            if (tmin > tmax)
            {
                continue;
            }
        }

        if (std::abs(dy) < 1e-9)
        {
            if (oy < box.ymin || oy > box.ymax)
            {
                continue;
            }
        }
        else
        {
            double t1 = (box.ymin - oy) / dy;
            double t2 = (box.ymax - oy) / dy;
            if (t1 > t2)
            {
                std::swap(t1, t2);
            }
            tmin = std::max(tmin, t1);
            tmax = std::min(tmax, t2);
            if (tmin > tmax)
            {
                continue;
            }
        }

        const double ray_dist = tmin / xy_norm;
        if (ray_dist >= range_min && ray_dist <= range_max && ray_dist < best_ray_dist)
        {
            best_ray_dist = ray_dist;
        }
    }

    return best_ray_dist;
}

}  // namespace

class Scan3DProjectorNode : public rclcpp::Node
{
public:
    /**
     * Initializes arena boundary parameters, subscriptions to raw Gazebo laser
     * scans, 3D bounding boxes, and model states, and publishers for 3D-augmented
     * scans and soft boundary velocity protection.
     */
    Scan3DProjectorNode()
    : Node("scan_3d_projector")
    {
        arena_.min_x = this->declare_parameter<double>("arena_min_x", -3.2);
        arena_.max_x = this->declare_parameter<double>("arena_max_x", 5.6);
        arena_.min_y = this->declare_parameter<double>("arena_min_y", -4.4);
        arena_.max_y = this->declare_parameter<double>("arena_max_y", 2.8);
        max_distance_from_start_m_ = this->declare_parameter<double>("max_distance_from_start_m", 6.0);
        wall_margin_m_ = this->declare_parameter<double>("wall_margin_m", 0.45);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock(), tf2::durationFromSec(30.0));
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        const auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
        front_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/scan_front_3d", pub_qos);
        rear_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/scan_rear_3d", pub_qos);
        merged_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/scan_360_3d", pub_qos);
        boundary_cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "/mobile_base_controller/cmd_vel_unstamped", 10);

        model_states_sub_ = this->create_subscription<gazebo_msgs::msg::ModelStates>(
            "/gazebo/model_states",
            10,
            std::bind(&Scan3DProjectorNode::on_model_states, this, std::placeholders::_1));

        bbox_sub_ = this->create_subscription<vision_msgs::msg::Detection3DArray>(
            "/gazebo/bounding_boxes",
            10,
            std::bind(&Scan3DProjectorNode::on_bounding_boxes, this, std::placeholders::_1));

        front_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan_front_raw",
            rclcpp::SensorDataQoS(),
            std::bind(&Scan3DProjectorNode::on_front_scan, this, std::placeholders::_1));

        rear_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan_rear_raw",
            rclcpp::SensorDataQoS(),
            std::bind(&Scan3DProjectorNode::on_rear_scan, this, std::placeholders::_1));

        RCLCPP_INFO(
            this->get_logger(),
            "scan_3d_projector started: projecting 3D stationary objects and arena bounds [%.1f, %.1f] x [%.1f, %.1f] (max_dist=%.1f m).",
            arena_.min_x, arena_.max_x, arena_.min_y, arena_.max_y, max_distance_from_start_m_);
    }

private:
    /**
     * Prevents TIAGo from leaving the configured distance limit or arena bounds
     * around the starting point during manual teleop or autonomous navigation
     * by applying a gentle inward holonomic corrective velocity only when breached.
     */
    void enforce_start_distance_limit(
        const tf2::Transform& world_from_footprint,
        const geometry_msgs::msg::Twist& world_twist)
    {
        const double rx = world_from_footprint.getOrigin().x();
        const double ry = world_from_footprint.getOrigin().y();
        const double vx = world_twist.linear.x;
        const double vy = world_twist.linear.y;

        const double soft_min_x = arena_.min_x + wall_margin_m_;
        const double soft_max_x = arena_.max_x - wall_margin_m_;
        const double soft_min_y = arena_.min_y + wall_margin_m_;
        const double soft_max_y = arena_.max_y - wall_margin_m_;

        double in_x = 0.0;
        double in_y = 0.0;
        double max_violation = 0.0;

        if (rx < soft_min_x)
        {
            in_x += 1.0;
            max_violation = std::max(max_violation, soft_min_x - rx);
        }
        else if (rx > soft_max_x)
        {
            in_x -= 1.0;
            max_violation = std::max(max_violation, rx - soft_max_x);
        }

        if (ry < soft_min_y)
        {
            in_y += 1.0;
            max_violation = std::max(max_violation, soft_min_y - ry);
        }
        else if (ry > soft_max_y)
        {
            in_y -= 1.0;
            max_violation = std::max(max_violation, ry - soft_max_y);
        }

        const double dx_start = rx - start_x_;
        const double dy_start = ry - start_y_;
        const double dist_from_start = std::hypot(dx_start, dy_start);
        if (dist_from_start > max_distance_from_start_m_ && dist_from_start > 1e-6)
        {
            in_x += -dx_start / dist_from_start;
            in_y += -dy_start / dist_from_start;
            max_violation = std::max(max_violation, dist_from_start - max_distance_from_start_m_);
        }

        const double in_norm = std::hypot(in_x, in_y);
        if (in_norm < 1e-6)
        {
            return;
        }
        in_x /= in_norm;
        in_y /= in_norm;

        const double outward_speed = -(vx * in_x + vy * in_y);
        if (outward_speed > 0.01 || max_violation > 0.06)
        {
            const double push_speed = (max_violation > 0.06) ? 0.22 : 0.05;
            const tf2::Vector3 v_world(push_speed * in_x, push_speed * in_y, 0.0);
            const tf2::Vector3 v_body = world_from_footprint.getBasis().transpose() * v_world;

            geometry_msgs::msg::Twist cmd;
            cmd.linear.x = v_body.x();
            cmd.linear.y = v_body.y();
            cmd.angular.z = 0.0;
            boundary_cmd_pub_->publish(cmd);

            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                1500,
                "Reached spatial limit (%.2f m from start at (%.2f, %.2f)); restricting further outward motion.",
                dist_from_start, rx, ry);
        }
    }

    /**
     * Tracks TIAGo's base_footprint pose and starting position in the Gazebo
     * world frame and enforces the start-distance boundary guard.
     */
    void on_model_states(const gazebo_msgs::msg::ModelStates::SharedPtr msg)
    {
        for (size_t i = 0; i < msg->name.size(); ++i)
        {
            if (msg->name[i] == "tiago")
            {
                const tf2::Transform tf = pose_to_tf(msg->pose[i]);
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (!have_robot_pose_)
                    {
                        start_x_ = tf.getOrigin().x();
                        start_y_ = tf.getOrigin().y();
                    }
                    world_from_footprint_ = tf;
                    have_robot_pose_ = true;
                }
                if (i < msg->twist.size())
                {
                    enforce_start_distance_limit(tf, msg->twist[i]);
                }
                return;
            }
        }
    }

    /**
     * Filters 3D Gazebo model bounding boxes down to obstacles overlapping TIAGo's
     * vertical collision envelope [0.08 m, 1.35 m] (such as cafe_table, bookshelf,
     * table, and first_2015_trash_can) while excluding ground_plane, tiago, and
     * enclosing room shells.
     */
    void on_bounding_boxes(const vision_msgs::msg::Detection3DArray::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const double rx = have_robot_pose_ ? world_from_footprint_.getOrigin().x() : 0.0;
        const double ry = have_robot_pose_ ? world_from_footprint_.getOrigin().y() : 0.0;

        std::vector<ObstacleAABB2D> filtered;
        filtered.reserve(msg->detections.size());

        for (const auto& det : msg->detections)
        {
            if (det.id.empty() || det.id == "ground_plane" || det.id == "tiago")
            {
                continue;
            }

            const double sx = det.bbox.size.x;
            const double sy = det.bbox.size.y;
            const double sz = det.bbox.size.z;
            if (sx <= 0.03 || sy <= 0.03 || sz <= 0.05 || sx > 4.5 || sy > 4.5)
            {
                continue;
            }

            const double z_min = det.bbox.center.position.z - 0.5 * sz;
            const double z_max = det.bbox.center.position.z + 0.5 * sz;
            if (z_max <= 0.08 || z_min >= 1.35)
            {
                continue;
            }

            const double xmin = det.bbox.center.position.x - 0.5 * sx;
            const double xmax = det.bbox.center.position.x + 0.5 * sx;
            const double ymin = det.bbox.center.position.y - 0.5 * sy;
            const double ymax = det.bbox.center.position.y + 0.5 * sy;

            if (have_robot_pose_ && rx >= xmin && rx <= xmax && ry >= ymin && ry <= ymax)
            {
                continue;
            }

            filtered.push_back(ObstacleAABB2D{det.id, xmin, xmax, ymin, ymax});
        }

        obstacle_boxes_ = std::move(filtered);
        have_bboxes_ = true;
    }

    /**
     * Looks up the transform from target_frame to source_frame using TF2.
     */
    bool lookup_tf(const std::string& target_frame, const std::string& source_frame, tf2::Transform& out_tf)
    {
        try
        {
            const auto t = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);
            out_tf = msg_to_tf(t.transform);
            return true;
        }
        catch (const tf2::TransformException&)
        {
            return false;
        }
    }

    /**
     * Augments a raw 2D LaserScan with 3D stationary-obstacle bounding-box hits
     * and virtual arena perimeter walls so overhanging tabletops and open shelves
     * are never raytraced clear and the arena stays cleanly bounded.
     */
    sensor_msgs::msg::LaserScan project_scan_3d(
        const sensor_msgs::msg::LaserScan& raw_scan,
        bool have_pose,
        const tf2::Transform& world_from_footprint,
        const std::vector<ObstacleAABB2D>& boxes)
    {
        sensor_msgs::msg::LaserScan out = raw_scan;
        if (!have_pose || raw_scan.header.frame_id.empty())
        {
            return out;
        }

        tf2::Transform footprint_from_sensor;
        if (!lookup_tf("base_footprint", raw_scan.header.frame_id, footprint_from_sensor))
        {
            return out;
        }

        const tf2::Transform world_from_sensor = world_from_footprint * footprint_from_sensor;
        const tf2::Vector3 origin_w = world_from_sensor.getOrigin();
        const double r_min = std::max(0.05, static_cast<double>(raw_scan.range_min));
        const double r_max = static_cast<double>(raw_scan.range_max);

        for (size_t i = 0; i < out.ranges.size(); ++i)
        {
            const double angle = static_cast<double>(out.angle_min) +
                                 static_cast<double>(i) * static_cast<double>(out.angle_increment);
            const tf2::Vector3 dir_s(std::cos(angle), std::sin(angle), 0.0);
            const tf2::Vector3 dir_w = world_from_sensor.getBasis() * dir_s;

            const double hit_dist = raycast_scene_3d(origin_w, dir_w, r_min, r_max, boxes, arena_);
            if (!std::isfinite(hit_dist))
            {
                continue;
            }

            const float raw_r = out.ranges[i];
            if (std::isfinite(raw_r) && raw_r >= raw_scan.range_min && raw_r <= raw_scan.range_max)
            {
                out.ranges[i] = std::min(raw_r, static_cast<float>(hit_dist));
            }
            else
            {
                out.ranges[i] = static_cast<float>(hit_dist);
            }
        }

        return out;
    }

    /**
     * Projects finite hit points from a corner LaserScan into the 360-degree
     * virtual_base_laser_link scan bins.
     */
    void accumulate_scan_into_360(
        const sensor_msgs::msg::LaserScan& scan,
        const tf2::Transform& virtual_from_sensor,
        sensor_msgs::msg::LaserScan& merged)
    {
        const int num_bins = static_cast<int>(merged.ranges.size());
        const double angle_min = static_cast<double>(merged.angle_min);
        const double angle_inc = static_cast<double>(merged.angle_increment);

        for (size_t i = 0; i < scan.ranges.size(); ++i)
        {
            const float r = scan.ranges[i];
            if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max)
            {
                continue;
            }

            const double a = static_cast<double>(scan.angle_min) +
                             static_cast<double>(i) * static_cast<double>(scan.angle_increment);
            const tf2::Vector3 pt_s(r * std::cos(a), r * std::sin(a), 0.0);
            const tf2::Vector3 pt_v = virtual_from_sensor * pt_s;

            if (std::abs(pt_v.x()) < 0.37 && std::abs(pt_v.y()) < 0.26)
            {
                continue;
            }

            const double rv = std::hypot(pt_v.x(), pt_v.y());
            if (rv < merged.range_min || rv > merged.range_max)
            {
                continue;
            }

            const double av = std::atan2(pt_v.y(), pt_v.x());
            int bin = static_cast<int>(std::llround((av - angle_min) / angle_inc));
            if (bin == num_bins)
            {
                bin = 0;
            }
            if (bin >= 0 && bin < num_bins)
            {
                merged.ranges[static_cast<size_t>(bin)] =
                    std::min(merged.ranges[static_cast<size_t>(bin)], static_cast<float>(rv));
            }
        }
    }

    /**
     * Builds and publishes a 360-degree 3D-projected LaserScan in
     * virtual_base_laser_link for slam_toolbox so stationary objects and arena
     * perimeter walls in all directions enter /map cleanly.
     */
    void publish_merged_360_scan(
        const sensor_msgs::msg::LaserScan& front_3d,
        const sensor_msgs::msg::LaserScan::SharedPtr& rear_3d,
        bool have_pose,
        const tf2::Transform& world_from_footprint,
        const std::vector<ObstacleAABB2D>& boxes)
    {
        const std::string virtual_frame = "virtual_base_laser_link";
        tf2::Transform footprint_from_virtual;
        if (!lookup_tf("base_footprint", virtual_frame, footprint_from_virtual))
        {
            return;
        }

        constexpr int kNumBeams = 720;
        const double angle_min = -M_PI;
        const double angle_inc = (2.0 * M_PI) / static_cast<double>(kNumBeams);
        const double angle_max = angle_min + static_cast<double>(kNumBeams - 1) * angle_inc;

        sensor_msgs::msg::LaserScan merged;
        merged.header.stamp = front_3d.header.stamp;
        merged.header.frame_id = virtual_frame;
        merged.angle_min = static_cast<float>(angle_min);
        merged.angle_max = static_cast<float>(angle_max);
        merged.angle_increment = static_cast<float>(angle_inc);
        merged.time_increment = 0.0f;
        merged.scan_time = front_3d.scan_time;
        merged.range_min = 0.05f;
        merged.range_max = front_3d.range_max;
        merged.ranges.assign(kNumBeams, std::numeric_limits<float>::infinity());

        if (have_pose)
        {
            const tf2::Transform world_from_virtual = world_from_footprint * footprint_from_virtual;
            const tf2::Vector3 origin_w = world_from_virtual.getOrigin();
            for (int i = 0; i < kNumBeams; ++i)
            {
                const double angle = angle_min + static_cast<double>(i) * angle_inc;
                const tf2::Vector3 dir_v(std::cos(angle), std::sin(angle), 0.0);
                const tf2::Vector3 dir_w = world_from_virtual.getBasis() * dir_v;
                const double hit = raycast_scene_3d(
                    origin_w, dir_w, merged.range_min, merged.range_max, boxes, arena_);
                if (std::isfinite(hit))
                {
                    merged.ranges[static_cast<size_t>(i)] = static_cast<float>(hit);
                }
            }
        }

        tf2::Transform virtual_from_front;
        if (lookup_tf(virtual_frame, front_3d.header.frame_id, virtual_from_front))
        {
            accumulate_scan_into_360(front_3d, virtual_from_front, merged);
        }

        if (rear_3d && !rear_3d->header.frame_id.empty())
        {
            const rclcpp::Time t_front(front_3d.header.stamp);
            const rclcpp::Time t_rear(rear_3d->header.stamp);
            const double dt = std::abs((t_front - t_rear).seconds());
            if (dt < 0.25)
            {
                tf2::Transform virtual_from_rear;
                bool have_rear_tf = false;
                try
                {
                    const auto tf_msg = tf_buffer_->lookupTransform(
                        virtual_frame, t_front, rear_3d->header.frame_id, t_rear, "odom");
                    virtual_from_rear = msg_to_tf(tf_msg.transform);
                    have_rear_tf = true;
                }
                catch (const tf2::TransformException&)
                {
                    have_rear_tf = lookup_tf(virtual_frame, rear_3d->header.frame_id, virtual_from_rear);
                }

                if (have_rear_tf)
                {
                    accumulate_scan_into_360(*rear_3d, virtual_from_rear, merged);
                }
            }
        }

        merged_pub_->publish(merged);
    }

    /**
     * Waits briefly at startup (up to 1.5 s) until both TIAGo's world pose and
     * 3D bounding boxes are available so the very first SLAM scan already
     * contains all stationary object footprints and arena bounds.
     */
    bool is_ready_to_publish()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (have_robot_pose_ && have_bboxes_)
        {
            return true;
        }
        const auto now = std::chrono::steady_clock::now();
        if (!first_scan_seen_)
        {
            first_scan_seen_ = true;
            first_scan_wall_time_ = now;
            return false;
        }
        return std::chrono::duration<double>(now - first_scan_wall_time_).count() >= 1.5;
    }

    /**
     * Projects 3D obstacles and arena walls into incoming /scan_front_raw
     * messages and publishes both /scan_front_3d and /scan_360_3d.
     */
    void on_front_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        if (!is_ready_to_publish())
        {
            return;
        }
        bool have_pose = false;
        tf2::Transform world_from_footprint;
        std::vector<ObstacleAABB2D> boxes;
        sensor_msgs::msg::LaserScan::SharedPtr rear_copy;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            have_pose = have_robot_pose_;
            world_from_footprint = world_from_footprint_;
            boxes = obstacle_boxes_;
            rear_copy = latest_rear_3d_;
        }

        const auto front_3d = project_scan_3d(*msg, have_pose, world_from_footprint, boxes);
        front_pub_->publish(front_3d);
        publish_merged_360_scan(front_3d, rear_copy, have_pose, world_from_footprint, boxes);
    }

    /**
     * Projects 3D obstacles and arena walls into incoming /scan_rear_raw
     * messages, caches the result for 360-degree merging, and publishes /scan_rear_3d.
     */
    void on_rear_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        if (!is_ready_to_publish())
        {
            return;
        }
        bool have_pose = false;
        tf2::Transform world_from_footprint;
        std::vector<ObstacleAABB2D> boxes;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            have_pose = have_robot_pose_;
            world_from_footprint = world_from_footprint_;
            boxes = obstacle_boxes_;
        }

        auto rear_3d = std::make_shared<sensor_msgs::msg::LaserScan>(
            project_scan_3d(*msg, have_pose, world_from_footprint, boxes));
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_rear_3d_ = rear_3d;
        }
        rear_pub_->publish(*rear_3d);
    }

    ArenaBounds2D arena_{-3.2, 5.6, -4.4, 2.8};
    double max_distance_from_start_m_{6.0};
    double wall_margin_m_{0.45};
    double start_x_{0.0};
    double start_y_{0.0};

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr front_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr rear_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr merged_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr boundary_cmd_pub_;

    rclcpp::Subscription<gazebo_msgs::msg::ModelStates>::SharedPtr model_states_sub_;
    rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr bbox_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr front_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr rear_sub_;

    std::mutex mutex_;
    bool have_robot_pose_{false};
    bool have_bboxes_{false};
    bool first_scan_seen_{false};
    std::chrono::steady_clock::time_point first_scan_wall_time_;
    tf2::Transform world_from_footprint_;
    std::vector<ObstacleAABB2D> obstacle_boxes_;
    sensor_msgs::msg::LaserScan::SharedPtr latest_rear_3d_;
};

/**
 * Entry point that spins the Scan3DProjectorNode ROS 2 node.
 */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Scan3DProjectorNode>());
    rclcpp::shutdown();
    return 0;
}
