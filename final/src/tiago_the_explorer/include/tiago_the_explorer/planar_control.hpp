#ifndef PLANAR_CONTROL_HPP
#define PLANAR_CONTROL_HPP

#include <algorithm>
#include <cmath>

#include <geometry_msgs/msg/pose.hpp>

/** Small helpers for driving an omnidirectional base from Gazebo ground-truth poses. */
namespace planar_control
{

inline double wrap_angle(double a)
{
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

inline double yaw_of(const geometry_msgs::msg::Pose& p)
{
    const auto& q = p.orientation;
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

inline double clip(double v, double limit)
{
    return std::max(-limit, std::min(limit, v));
}

/** Rotates a velocity given in the world frame into the robot frame (robot heading = yaw). */
inline void world_to_base(double wx, double wy, double yaw, double& bx, double& by)
{
    bx = std::cos(yaw) * wx + std::sin(yaw) * wy;
    by = -std::sin(yaw) * wx + std::cos(yaw) * wy;
}

}  // namespace planar_control

#endif
