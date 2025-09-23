// Utilities for VIO bridge
#ifndef VIO_BRIDGE__UTILS_H_
#define VIO_BRIDGE__UTILS_H_

#include <array>
#include <rclcpp/rclcpp.hpp>

namespace vio_bridge::utils {

// Decide if zero-stamp correction should be suppressed under ROS time.
bool forbid_stamp_correction(const rclcpp::Clock & clock, bool disable_when_ros_time);

// Get a non-zero time; fallback to system clock and a small constant if needed.
rclcpp::Time now_nonzero(const rclcpp::Node & node);

// Symmetrize 6x6 covariance and clamp diagonal to non-negative.
void symmetrize_and_clamp(std::array<double, 36> & C);

}  // namespace vio_bridge::utils

#endif  // VIO_BRIDGE__UTILS_H_

