#pragma once

#include <mutex>
#include <string>

#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>

#include "auto_aim_interfaces/msg/dart_states.hpp"
#include "auto_aim_interfaces/msg/lights.hpp"
#include "rm_serial_driver/event_handler/basic_event_handler.hpp"
#include "rm_serial_driver/serial_writer/basic_serial_writer.hpp"

// Declare concrete handlers and writers here; keep registration in their .cpp files.
namespace rm_serial_driver::handler
{
class InitializationHandler : public BasicEventHandler
{
public:
  explicit InitializationHandler(rclcpp::Node * _node, const std::string & _name);
  void handleEvent(const ReceivePacket & _packet) override;

private:
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr initialized_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reset_pub_;
  bool last_initialized_{false};
};

class DistanceHandler : public BasicEventHandler
{
public:
  explicit DistanceHandler(rclcpp::Node * _node, const std::string & _name);
  void handleEvent(const ReceivePacket & _packet) override;

private:
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr distance_pub_;
};
}  // namespace rm_serial_driver::handler

namespace rm_serial_driver::writer
{
class DyawWriter : public BasicSerialWriter
{
public:
  DyawWriter(rclcpp::Node * _node, const std::string & _name, WriteSerialFn _fn);

private:
  using DartStates = auto_aim_interfaces::msg::DartStates;
  using Lights = auto_aim_interfaces::msg::Lights;

  void dyawSubCallback(const DartStates::ConstSharedPtr & _message);
  void positionSubCallback(const Lights::ConstSharedPtr & _message);

  // Caller must hold mutex_; sends dyaw followed by the three position slots.
  void send();

  rclcpp::Subscription<DartStates>::SharedPtr dyaw_sub_;
  rclcpp::Subscription<Lights>::SharedPtr position_sub_;

  std::mutex mutex_;
  bool has_dyaw_{false};
  bool has_position_{false};
  float dyaw_{0.0F};
  float x_{0.0F};
  float y_{0.0F};
  float z_{0.0F};
};
}  // namespace rm_serial_driver::writer
