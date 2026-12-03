#include "rm_serial_driver/serial_data.hpp"

#include <cmath>

namespace rm_serial_driver::handler
{
InitializationHandler::InitializationHandler(rclcpp::Node * _node, const std::string & _name)
: BasicEventHandler(_node, _name)
{
  initialized_pub_ = node_->create_publisher<std_msgs::msg::Bool>(
    "serial_driver/initialized", rclcpp::QoS(10).reliable().transient_local());
  reset_pub_ = node_->create_publisher<std_msgs::msg::Bool>("serial_driver/reset", 10);
}

void InitializationHandler::handleEvent(const ReceivePacket & _packet)
{
  const float status = readFloat<0>(_packet);
  if (!std::isfinite(status)) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "Ignoring non-finite gimbal initialization status: %.3f", status);
    return;
  }

  const bool initialized = status != 0.0F;
  std_msgs::msg::Bool initialized_msg;
  initialized_msg.data = initialized;
  initialized_pub_->publish(initialized_msg);

  if (initialized != last_initialized_) {
    std_msgs::msg::Bool reset_msg;
    reset_msg.data = initialized;
    reset_pub_->publish(reset_msg);
    last_initialized_ = initialized;
  }
}

DistanceHandler::DistanceHandler(rclcpp::Node * _node, const std::string & _name)
: BasicEventHandler(_node, _name)
{
  distance_pub_ = node_->create_publisher<std_msgs::msg::Float32>(
    "serial_driver/distance_m", rclcpp::SensorDataQoS());
}

void DistanceHandler::handleEvent(const ReceivePacket & _packet)
{
  const float distance_m = readFloat<1>(_packet);
  if (!std::isfinite(distance_m) || distance_m <= 0.0F) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "Ignoring invalid laser distance: %.3f", distance_m);
    return;
  }

  std_msgs::msg::Float32 distance_msg;
  distance_msg.data = distance_m;
  distance_pub_->publish(distance_msg);
}

}  // namespace rm_serial_driver::handler

REGISTER_EVENT_HANDLER(rm_serial_driver::handler::InitializationHandler);
REGISTER_EVENT_HANDLER(rm_serial_driver::handler::DistanceHandler);
