#include "rm_serial_driver/serial_data.hpp"
// Add concrete handler implementations here and register them below.
namespace rm_serial_driver::handler
{
YawHandler::YawHandler(rclcpp::Node * _node, const std::string & _name)
: BasicEventHandler(_node, _name)
{
  yaw_pub_ = node_->create_publisher<std_msgs::msg::Float32>(
    "serial_driver/pose", 0);
}
void YawHandler::handleEvent(const ReceivePacket & _packet)
{
  std_msgs::msg::Float32 yaw;
  yaw.data = readFloat<0>(_packet);
  yaw_pub_->publish(yaw);
}
ResetHandler::ResetHandler(rclcpp::Node * _node, const std::string & _name)
: BasicEventHandler(_node, _name)
{
  reset_pub_ = node_->create_publisher<std_msgs::msg::Bool>("serial_driver/reset", 10);
}

void ResetHandler::handleEvent(const ReceivePacket & _packet)
{
  const bool reset = readFloat<0>(_packet) != 0.0F;
  std_msgs::msg::Bool msg;
  msg.data = false;
  if (reset && !last_reset_) {          // 上升沿才发，避免持续置位时每帧重置
    msg.data = true;
  }
  reset_pub_->publish(msg);
  last_reset_ = reset;
}


}  // namespace rm_serial_driver::handler

REGISTER_EVENT_HANDLER(rm_serial_driver::handler::YawHandler);
REGISTER_EVENT_HANDLER(rm_serial_driver::handler::ResetHandler);
