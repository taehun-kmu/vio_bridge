// QoS utilities (structural refactor: extracted from VioBridgeNode)
#ifndef VIO_BRIDGE__QOS_H_
#define VIO_BRIDGE__QOS_H_

#include <rclcpp/rclcpp.hpp>
#include <string>

namespace vio_bridge::qos {

// Build rclcpp::QoS from string parameters. Throws std::invalid_argument on bad values.
rclcpp::QoS build_qos(const std::string & history,
                      int depth,
                      const std::string & reliability,
                      const std::string & durability);

} // namespace vio_bridge::qos

#endif // VIO_BRIDGE__QOS_H_

