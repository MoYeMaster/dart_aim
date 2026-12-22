#include "tracker/tracker_node.hpp"

#include <cmath>

namespace rm_auto_aim
{
    TrackerNode::TrackerNode(const rclcpp::NodeOptions & options) : Node("tracker_node", options)
    {
        const auto lights_topic = this->declare_parameter("lights_topic", "detector/lights");
        const auto reset_topic = this->declare_parameter("reset_topic","serial_driver/reset");
        const auto filtered_lights_topic =
            this->declare_parameter("filtered_lights_topic", "tracker/filtered_lights");
        const auto dart_states_topic =
            this->declare_parameter("dart_states_topic", "detector/dart_states");
        const auto markers_topic =
            this->declare_parameter("markers_topic", "tracker/markers");
        const double qp = this->declare_parameter("qp", 0.1);
        const double qv = this->declare_parameter("qv", 0.1);
        const double r = this->declare_parameter("r", 0.1);

        Eigen::VectorXd x0(4);
        x0 << 0, 0, 0, 0;
        Eigen::MatrixXd cov0 = Eigen::MatrixXd::Identity(4, 4) * 100;
        kf_.init(x0, cov0);
        kf_.setProcessNoise(qp, qv);
        kf_.setMeasurementNoise(r);
        last_time_ = this->now();

        lights_sub_ = this->create_subscription<auto_aim_interfaces::msg::Lights>(
            lights_topic, rclcpp::SensorDataQoS(), std::bind(&TrackerNode::lights_callback, this, std::placeholders::_1));
        reset_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            reset_topic, 10, std::bind(&TrackerNode::reset_callback, this, std::placeholders::_1));
        lights_pub_ = this->create_publisher<auto_aim_interfaces::msg::Lights>(filtered_lights_topic, 10);
        dart_states_pub_ =
            this->create_publisher<auto_aim_interfaces::msg::DartStates>(dart_states_topic, 10);
        timer_ = this->create_wall_timer(20ms, std::bind(&TrackerNode::timer_callback, this));
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(markers_topic, 10);
    }

    void TrackerNode::lights_callback(const auto_aim_interfaces::msg::Lights::SharedPtr msg)
    {
        has_measurement_ = false;
        if (msg->lights.empty())
        {
            // RCLCPP_WARN(this->get_logger(), "No lights detected.");
            return;
        }

        const auto & light = msg->lights[0];
        // muzzle_link: x 前、y 左、z 上；滤波横向 y 与前向 x，dyaw = atan2(y, x)
        double zx = light.pose.position.y;
        double zy = light.pose.position.x;
        if (zy <= 0.0)
        {
            RCLCPP_WARN(this->get_logger(), "Ignoring light with invalid depth: %.3f", zy);
            return;
        }

        current_time_ = this->now();
        const double dt = (current_time_ - last_time_).seconds();
        last_time_ = current_time_;
        if (dt > 0.0)
        {
            kf_.predict(dt);
        }

        kf_.update(zx, zy);
        measurement_header_ = msg->header;
        filtered_light_ = light;
        measurement_ = light.pose.position;
        has_measurement_ = true;

    }

    void TrackerNode::timer_callback()
    {
        // current_time_ = this->now();
        // const double dt = (current_time_ - last_time_).seconds();
        // last_time_ = current_time_;
        // if (dt > 0.0)
        // {
        //     kf_.predict(dt);
        // }

        if (!has_measurement_)
        {
            return;
        }

        Eigen::VectorXd state = kf_.getState();
        filtered_light_.pose.position.y = state(0);
        filtered_light_.pose.position.x = state(1);

        geometry_msgs::msg::Point estimate = measurement_;
        estimate.y = state(0);
        estimate.x = state(1);

        auto filtered_lights_msg = std::make_unique<auto_aim_interfaces::msg::Lights>();
        filtered_lights_msg->header = measurement_header_;
        filtered_lights_msg->header.stamp = current_time_;
        filtered_lights_msg->lights.push_back(filtered_light_);
        lights_pub_->publish(std::move(filtered_lights_msg));

        auto dart_states_msg = std::make_unique<auto_aim_interfaces::msg::DartStates>();
        dart_states_msg->dyaw = static_cast<float>(std::atan2(state(0), state(1)));
        dart_states_pub_->publish(std::move(dart_states_msg));
        publishMarker(measurement_, estimate);
    }

    void TrackerNode::publishMarker(const geometry_msgs::msg::Point &measurement,const geometry_msgs::msg::Point &estimate)
    {
        using Marker = visualization_msgs::msg::Marker;
        visualization_msgs::msg::MarkerArray marker_array;
        const auto stamp = this->now();

        auto makeSphere = [&](int id,
                          const geometry_msgs::msg::Point &point,
                          float r, float g, float b)
        {
        Marker marker;

        marker.header.frame_id = "ref";
        marker.header.stamp = stamp;

        marker.ns = "kalman";
        marker.id = id;

        marker.type = Marker::SPHERE;
        marker.action = Marker::ADD;

        marker.pose.position = point;
        marker.pose.orientation.w = 1.0;

        marker.scale.x = 0.15;
        marker.scale.y = 0.15;
        marker.scale.z = 0.15;

        marker.color.r = r;
        marker.color.g = g;
        marker.color.b = b;
        marker.color.a = 1.0;

        marker.lifetime =
            builtin_interfaces::msg::Duration();

        return marker;
        };

        marker_array.markers.push_back(makeSphere(0, measurement, 1.0, 0.0, 0.0));
        marker_array.markers.push_back(makeSphere(1, estimate, 0.0, 1.0, 0.0));
        trajectory_.push_back(estimate);
        if (trajectory_.size() > 300) {
            trajectory_.pop_front();
        }

        Marker trail;

        trail.header.frame_id = "ref";
        trail.header.stamp = stamp;

        trail.ns = "kalman";
        trail.id = 2;

        trail.type = Marker::LINE_STRIP;
        trail.action = Marker::ADD;

        trail.pose.orientation.w = 1.0;
        trail.scale.x = 0.025;
        trail.color.r = 0.0;
        trail.color.g = 0.4;
        trail.color.b = 1.0;
        trail.color.a = 1.0;

        trail.points.assign(
            trajectory_.begin(),
            trajectory_.end()
        );

        trail.lifetime =
            builtin_interfaces::msg::Duration();

        marker_array.markers.push_back(trail);

        // 发布
        marker_pub_->publish(marker_array);
    }

    void TrackerNode::reset_callback(const std_msgs::msg::Bool reset_msg)
    {
        if (!reset_msg.data || last_reset_signal_)
        {
            last_reset_signal_ = reset_msg.data;
            return;
        }
        has_measurement_ = false;
        trajectory_.clear();
    }
}

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::TrackerNode);
