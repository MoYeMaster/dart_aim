#ifndef TRACKER_NODE_HPP_
#define TRACKER_NODE_HPP_

#include <chrono>
#include <memory>
#include <deque>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/header.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "auto_aim_interfaces/msg/dart_states.hpp"
#include "auto_aim_interfaces/msg/lights.hpp"
#include "kalman_filter.hpp"

namespace rm_auto_aim
{
using namespace std::chrono_literals;   

class TrackerNode : public rclcpp::Node
{
public:
    explicit TrackerNode(const rclcpp::NodeOptions & options);

private:
    void timer_callback();
    void lights_callback(const auto_aim_interfaces::msg::Lights::SharedPtr msg);
    void reset_callback(const std_msgs::msg::Bool reset_msg);
    void publishMarker(const geometry_msgs::msg::Point &measurement,const geometry_msgs::msg::Point &estimate);

    rclcpp::Subscription<auto_aim_interfaces::msg::Lights>::SharedPtr lights_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reset_sub_;
    rclcpp::Publisher<auto_aim_interfaces::msg::Lights>::SharedPtr lights_pub_;
    rclcpp::Publisher<auto_aim_interfaces::msg::DartStates>::SharedPtr dart_states_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    std::deque<geometry_msgs::msg::Point> trajectory_;
    rclcpp::TimerBase::SharedPtr timer_;
    KalmanFilter kf_;
    rclcpp::Time last_time_;
    rclcpp::Time current_time_;
    std_msgs::msg::Header measurement_header_;
    auto_aim_interfaces::msg::Light filtered_light_;
    geometry_msgs::msg::Point measurement_;
    bool has_measurement_{false};
    bool last_reset_signal_ = false;
};
} // namespace rm_auto_aim

#endif  // TRACKER_NODE_HPP_