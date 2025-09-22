#include "vio_bridge/node.h"
#include "vio_bridge/qos.h"
#include <cmath>

namespace vio_bridge
{
  VioBridgeNode::VioBridgeNode(const rclcpp::NodeOptions & options)
  : Node("vio_bridge_node", options)
  {
    input_topic_ = this->declare_parameter < std::string > (
      "input_topic", std::string("/rtabmap/odom"));
    output_topic_ = this->declare_parameter < std::string > (
      "output_topic", std::string("/mavros/odometry/out"));

    // New QoS selection parameters
    const auto history = this->declare_parameter<std::string>("history", std::string("keep_last"));
    const auto depth = this->declare_parameter<int>("depth", 10);
    const auto reliability = this->declare_parameter<std::string>("reliability", std::string("reliable"));
    const auto durability = this->declare_parameter<std::string>("durability", std::string("volatile"));

    if (input_topic_.empty()) {
      RCLCPP_ERROR(this->get_logger(), "Parameter 'input_topic' must be non-empty.");
      throw std::invalid_argument("parameter 'input_topic' must be non-empty");
    }
    if (output_topic_.empty()) {
      RCLCPP_ERROR(this->get_logger(), "Parameter 'output_topic' must be non-empty.");
      throw std::invalid_argument("parameter 'output_topic' must be non-empty");
    }

    // Optional field override parameters (empty means pass-through)
    force_frame_id_ = this->declare_parameter<std::string>("force_frame_id", std::string(""));
    force_child_frame_id_ = this->declare_parameter<std::string>("force_child_frame_id", std::string(""));
    // Sanitization/validation toggles
    normalize_quaternion_ = this->declare_parameter<bool>("normalize_quaternion", false);
    symmetrize_covariance_ = this->declare_parameter<bool>("symmetrize_covariance", false);
    fill_header_stamp_if_zero_ = this->declare_parameter<bool>("fill_header_stamp_if_zero", false);
    disable_stamp_correction_when_ros_time_zero_ = this->declare_parameter<bool>(
      "disable_stamp_correction_when_ros_time_zero", true);
    strict_tf_ = this->declare_parameter<bool>("strict_tf", false);

    // Build QoS based on parameters (extracted utility)
    rclcpp::QoS qos = qos::build_qos(history, depth, reliability, durability);

    // Validate history value
    if (!(history == "keep_all" || history == "keep_last")) {
      RCLCPP_ERROR(this->get_logger(), "invalid value for parameter 'history': '%s'", history.c_str());
      throw std::invalid_argument("invalid value for parameter 'history'");
    }

    subscription_ = this->create_subscription < nav_msgs::msg::Odometry > (
      input_topic_,
      qos,
      std::bind(&VioBridgeNode::vio_callback, this, std::placeholders::_1));

    publisher_ = this->create_publisher < nav_msgs::msg::Odometry > (output_topic_, qos);

    RCLCPP_INFO(this->get_logger(), "VioBridgeNode has been started.");

    // Runtime parameter change support
    param_cb_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        // Start with current values
        auto history = this->get_parameter("history").as_string();
        auto depth = static_cast<int>(this->get_parameter("depth").as_int());
        auto reliability = this->get_parameter("reliability").as_string();
        auto durability = this->get_parameter("durability").as_string();
        auto force_frame_id = this->get_parameter("force_frame_id").as_string();
        auto force_child_frame_id = this->get_parameter("force_child_frame_id").as_string();
        auto normalize_quaternion = this->get_parameter("normalize_quaternion").as_bool();
        auto symmetrize_covariance = this->get_parameter("symmetrize_covariance").as_bool();
        auto fill_header_stamp_if_zero = this->get_parameter("fill_header_stamp_if_zero").as_bool();
        auto strict_tf = this->get_parameter("strict_tf").as_bool();
        auto disable_stamp_correction_when_ros_time_zero =
          this->get_parameter("disable_stamp_correction_when_ros_time_zero").as_bool();

        // Apply incoming updates
        for (const auto & p : params) {
          if (p.get_name() == "history" && p.get_type() == rclcpp::PARAMETER_STRING) history = p.as_string();
          if (p.get_name() == "depth" && p.get_type() == rclcpp::PARAMETER_INTEGER) depth = static_cast<int>(p.as_int());
          if (p.get_name() == "reliability" && p.get_type() == rclcpp::PARAMETER_STRING) reliability = p.as_string();
          if (p.get_name() == "durability" && p.get_type() == rclcpp::PARAMETER_STRING) durability = p.as_string();
          if (p.get_name() == "force_frame_id" && p.get_type() == rclcpp::PARAMETER_STRING) force_frame_id = p.as_string();
          if (p.get_name() == "force_child_frame_id" && p.get_type() == rclcpp::PARAMETER_STRING) force_child_frame_id = p.as_string();
          if (p.get_name() == "normalize_quaternion" && p.get_type() == rclcpp::PARAMETER_BOOL) normalize_quaternion = p.as_bool();
          if (p.get_name() == "symmetrize_covariance" && p.get_type() == rclcpp::PARAMETER_BOOL) symmetrize_covariance = p.as_bool();
          if (p.get_name() == "fill_header_stamp_if_zero" && p.get_type() == rclcpp::PARAMETER_BOOL) fill_header_stamp_if_zero = p.as_bool();
          if (p.get_name() == "strict_tf" && p.get_type() == rclcpp::PARAMETER_BOOL) strict_tf = p.as_bool();
          if (p.get_name() == "disable_stamp_correction_when_ros_time_zero" && p.get_type() == rclcpp::PARAMETER_BOOL)
            disable_stamp_correction_when_ros_time_zero = p.as_bool();
        }

        rcl_interfaces::msg::SetParametersResult result;
        try {
          auto qos = qos::build_qos(history, depth, reliability, durability);
          // Recreate subscription/publisher with new QoS
          subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
            input_topic_, qos,
            std::bind(&VioBridgeNode::vio_callback, this, std::placeholders::_1));
          publisher_ = this->create_publisher<nav_msgs::msg::Odometry>(output_topic_, qos);
          // Apply overrides atomically on success
          force_frame_id_ = force_frame_id;
          force_child_frame_id_ = force_child_frame_id;
          normalize_quaternion_ = normalize_quaternion;
          symmetrize_covariance_ = symmetrize_covariance;
          fill_header_stamp_if_zero_ = fill_header_stamp_if_zero;
          strict_tf_ = strict_tf;
          disable_stamp_correction_when_ros_time_zero_ = disable_stamp_correction_when_ros_time_zero;
          result.successful = true;
        } catch (const std::exception & e) {
          result.successful = false;
          result.reason = e.what();
        }
        return result;
      });
  }

  void VioBridgeNode::vio_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    auto out_msg = nav_msgs::msg::Odometry(*msg);
    // Timestamp fix if requested and zero
    if (fill_header_stamp_if_zero_ && out_msg.header.stamp.sec == 0 && out_msg.header.stamp.nanosec == 0u) {
      bool ros_clock = this->get_clock()->get_clock_type() == RCL_ROS_TIME;
      bool ros_time_active = false;
      bool clock_started = true; // default true for non-ROS clocks
      if (ros_clock) {
        try {
          ros_time_active = this->get_clock()->ros_time_is_active();
        } catch (const std::exception &){
          ros_time_active = true; // be conservative if query fails
        }
        try {
          clock_started = this->get_clock()->started();
        } catch (const std::exception &){
          clock_started = false;
        }
      }
      const bool forbid_correction = disable_stamp_correction_when_ros_time_zero_ && ros_clock && ros_time_active && !clock_started;
      if (!forbid_correction) {
        auto now = this->now();
        // As an extra guard, avoid writing zero stamps
        if (!(now.seconds() == 0 && now.nanoseconds() == 0)) {
          out_msg.header.stamp = now;
        }
      }
    }
    // Enforce frame ids if configured
    if (!force_frame_id_.empty()) {
      out_msg.header.frame_id = force_frame_id_;
    }
    if (!force_child_frame_id_.empty()) {
      out_msg.child_frame_id = force_child_frame_id_;
    }
    // Quaternion normalization / validation
    auto & q = out_msg.pose.pose.orientation;
    const bool any_nan = std::isnan(q.x) || std::isnan(q.y) || std::isnan(q.z) || std::isnan(q.w);
    if (any_nan && strict_tf_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Dropping message: NaN quaternion in strict_tf mode");
      return; // drop
    }
    double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (normalize_quaternion_ && norm > 0.0 && std::isfinite(norm)) {
      q.x /= norm; q.y /= norm; q.z /= norm; q.w /= norm;
    } else if (strict_tf_ && (norm == 0.0 || !std::isfinite(norm))) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Dropping message: invalid quaternion norm in strict_tf mode");
      return; // drop
    }
    // Covariance symmetrization/clamp diagonal (pose and twist)
    if (symmetrize_covariance_) {
      auto symmetrize_and_clamp = [](std::array<double, 36> & C){
        // Symmetrize C <- 0.5*(C + C^T)
        for (int i = 0; i < 6; ++i) {
          for (int j = i+1; j < 6; ++j) {
            const double a = C[i*6 + j];
            const double b = C[j*6 + i];
            const double m = 0.5 * (a + b);
            C[i*6 + j] = m;
            C[j*6 + i] = m;
          }
        }
        // Clamp diagonal to be non-negative (also fixes NaN)
        for (int i = 0; i < 6; ++i) {
          double & d = C[i*6 + i];
          if (!(d >= 0.0)) d = 0.0;
        }
      };
      symmetrize_and_clamp(out_msg.pose.covariance);
      symmetrize_and_clamp(out_msg.twist.covariance);
    }
    publisher_->publish(out_msg);
  }

  // QoS builder moved to vio_bridge::qos::build_qos (structural refactor)
}  // namespace vio_bridge

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(vio_bridge::VioBridgeNode)
