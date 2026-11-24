#include <utility>

#include "rm_serial_driver/serial_data.hpp"

// Add concrete writer implementations here and register them below.
namespace rm_serial_driver::writer
{

DyawWriter::DyawWriter(
  rclcpp::Node * _node, const std::string & _name, WriteSerialFn _fn)
: BasicSerialWriter(_node, _name, std::move(_fn))
{
  const auto dart_states_topic = node_->declare_parameter<std::string>(
    "dart_states_topic", "detector/dart_states");
  const auto target_position_topic = node_->declare_parameter<std::string>(
    "target_position_topic", "tracker/filtered_lights");

  dyaw_sub_ = node_->create_subscription<DartStates>(
    dart_states_topic, rclcpp::QoS(10),
    [this](const DartStates::ConstSharedPtr _message)
    {
      this->dyawSubCallback(_message);
    });

  position_sub_ = node_->create_subscription<Lights>(
    target_position_topic, rclcpp::QoS(10),
    [this](const Lights::ConstSharedPtr _message)
    {
      this->positionSubCallback(_message);
    });
}

void DyawWriter::dyawSubCallback(
  const DartStates::ConstSharedPtr & _message)
{
  if (_message == nullptr) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  dyaw_ = _message->dyaw;
  has_dyaw_ = true;
  send();
}

void DyawWriter::positionSubCallback(
  const Lights::ConstSharedPtr & _message)
{
  if (_message == nullptr || _message->lights.empty()) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  const auto & position = _message->lights.front().pose.position;
  x_ = static_cast<float>(position.x);
  y_ = static_cast<float>(position.y);
  z_ = static_cast<float>(position.z);
  has_position_ = true;
  send();
}

void DyawWriter::send()
{
  // Wait until both sources have produced a sample so the first frame is coherent.
  if (!has_dyaw_ || !has_position_) {
    return;
  }
  // Slots: dyaw (rad), x/y/z (m) of the tracker-filtered target position.
  writeSerial_(rm_serial_driver::makeDataPacket(dyaw_, x_, y_, z_));
}

}  // namespace rm_serial_driver::writer

REGISTER_SERIAL_WRITER(rm_serial_driver::writer::DyawWriter);
