#ifndef VIO_BRIDGE__VIO_BRIDGE_NODE_H_
#define VIO_BRIDGE__VIO_BRIDGE_NODE_H_

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>

namespace vio_bridge {
class VioBridgeNode: public rclcpp::Node {
public:
    explicit VioBridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    virtual ~VioBridgeNode() = default;

    // Test helpers: expose actual QoS for verification
    rclcpp::QoS get_input_qos() const { return subscription_->get_actual_qos(); }
    rclcpp::QoS get_output_qos() const { return publisher_->get_actual_qos(); }

  private:
    void vio_callback(const nav_msgs::msg::Odometry::SharedPtr msg);

    rclcpp::Subscription < nav_msgs::msg::Odometry > ::SharedPtr subscription_;
    rclcpp::Publisher < nav_msgs::msg::Odometry > ::SharedPtr publisher_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
    std::string input_topic_;
    std::string output_topic_;
    // Optional field overrides
    std::string force_frame_id_;
    std::string force_child_frame_id_;
    // Sanitization/validation toggles
    bool normalize_quaternion_ {false};
    bool symmetrize_covariance_ {false};
    bool fill_header_stamp_if_zero_ {false};
    bool strict_tf_ {false};
    // Timestamp policy: when ROS time is enabled but unstarted (0), do not correct zero stamps
    bool disable_stamp_correction_when_ros_time_zero_ {true};
  };
}  // namespace vio_bridge

#endif  // VIO_BRIDGE__VIO_BRIDGE_NODE_H_
