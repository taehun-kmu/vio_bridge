// Introspection tests: read child_frame_id/frame_id via reflection
#include <catch2/catch.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>

#include "vio_bridge/introspection.h"
#include "vio_bridge/constants.h"

using nav_msgs::msg::Odometry;

TEST_CASE("ShouldReadChildFrameIdViaIntrospection", "[introspection]") {
  Odometry msg; msg.child_frame_id = "base_link";
  const auto* ts = rosidl_typesupport_introspection_cpp::get_message_type_support_handle<Odometry>();
  std::string out;
  const bool ok = vio_bridge::introspection::try_read_string_field(
    &msg, ts, vio_bridge::constants::kFieldChildFrameId, out);
  REQUIRE(ok);
  REQUIRE(out == std::string("base_link"));
}

TEST_CASE("ShouldFallbackWhenFieldMissing", "[introspection]") {
  Odometry msg; // frame_id empty by default
  const auto* ts = rosidl_typesupport_introspection_cpp::get_message_type_support_handle<Odometry>();
  std::string out;
  const bool ok = vio_bridge::introspection::try_read_string_field(
    &msg, ts, "no_such_field", out);
  REQUIRE_FALSE(ok);
}
