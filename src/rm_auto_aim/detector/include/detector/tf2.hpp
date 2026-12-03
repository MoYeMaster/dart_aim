#ifndef DETECTOR__TF2_HPP_
#define DETECTOR__TF2_HPP_

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.hpp>

namespace rm_auto_aim
{

class TFProcessor
{
public:
    TFProcessor(rclcpp::Node & node);

    enum class FrameType{
      DYNAMIC,
      STATIC
    };
    bool TransformPoint(const rclcpp::Time &stamp,geometry_msgs::msg::PointStamped &transformed_point, const std::string source_frame,const std::string target_frame,
      const double x,const double y,const double z, double timeout_s = 0.1);
    bool TransformVector(const rclcpp::Time &stamp,geometry_msgs::msg::Vector3Stamped &transformed_vector, const std::string source_frame,const std::string target_frame,
      const double x,const double y,const double z, double timeout_s = 0.1);
    bool LookupTransform(
      const std::string& target_frame,
      const std::string& source_frame,
      const rclcpp::Time& stamp,
      geometry_msgs::msg::TransformStamped& result,
      double timeout_s = 0.1);
    void PublishFrame(const rclcpp::Time& stamp,
      const std::string& parent_frame,
      const std::string& child_frame,
      const geometry_msgs::msg::Point& position,
      const geometry_msgs::msg::Quaternion& orientation,
      FrameType type = FrameType::DYNAMIC);
    void PublishFrame(const rclcpp::Time& stamp,
      const std::string& parent_frame,
      const std::string& child_frame,
      const geometry_msgs::msg::Point& position,
      double roll,double pitch,double yaw,
      FrameType type = FrameType::DYNAMIC);
    void PublishFrame(const rclcpp::Time& stamp,
      const std::string& parent_frame,
      const std::string& child_frame,
      const geometry_msgs::msg::Pose& pose,
      FrameType type = FrameType::DYNAMIC);
    static geometry_msgs::msg::Quaternion RPYtoQuaternion(double roll,double pitch,double yaw);
private:
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster_;
};

}  // namespace rm_auto_aim

#endif
