#include "detector/tf2.hpp"

#include <tf2/exceptions.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace rm_auto_aim
{

TFProcessor::TFProcessor(rclcpp::Node & node) :
    tf_buffer_(std::make_shared<tf2_ros::Buffer>(node.get_clock())),
    tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, &node)),
    tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(node)),
    tf_static_broadcaster_(std::make_shared<tf2_ros::StaticTransformBroadcaster>(node))
{
}

bool TFProcessor::TransformPoint(const rclcpp::Time &stamp,geometry_msgs::msg::PointStamped &transformed_point, const std::string source_frame,const std::string target_frame,
    const double x,const double y,const double z, double timeout_s)
{
    geometry_msgs::msg::PointStamped input;
    input.header.frame_id = source_frame;
    input.header.stamp = stamp;
    input.point.x = x;
    input.point.y = y;
    input.point.z = z;

    try
    {
      transformed_point = tf_buffer_->transform(
        input, target_frame, tf2::durationFromSec(timeout_s));
    }
    catch (const tf2::TransformException &)
    {
      return false;
    }

    return true;
}

bool TFProcessor::TransformVector(const rclcpp::Time &stamp,geometry_msgs::msg::Vector3Stamped &transformed_vector, const std::string source_frame,const std::string target_frame,
    const double x,const double y,const double z, double timeout_s)
{
    geometry_msgs::msg::Vector3Stamped input;
    input.header.frame_id = source_frame;
    input.header.stamp = stamp;
    input.vector.x = x;
    input.vector.y = y;
    input.vector.z = z;

    try
    {
      transformed_vector = tf_buffer_->transform(
        input, target_frame, tf2::durationFromSec(timeout_s));
    }
    catch (const tf2::TransformException &)
    {
      return false;
    }

    return true;
}

bool TFProcessor::LookupTransform(
    const std::string& target_frame,
    const std::string& source_frame,
    const rclcpp::Time& stamp,
    geometry_msgs::msg::TransformStamped& result,
    double timeout_s)
{
    try
    {
        result = tf_buffer_->lookupTransform(
            target_frame,
            source_frame,
            stamp,
            tf2::durationFromSec(timeout_s)
        );

        return true;
    }
    catch (const tf2::TransformException &)
    {
        return false;
    }
}

void TFProcessor::PublishFrame(
    const rclcpp::Time& stamp,
    const std::string& parent_frame,
    const std::string& child_frame,
    const geometry_msgs::msg::Point& position,
    const geometry_msgs::msg::Quaternion& orientation,
    FrameType type)
{
    geometry_msgs::msg::TransformStamped tf;

    tf.header.stamp = stamp;
    tf.header.frame_id = parent_frame;
    tf.child_frame_id = child_frame;

    tf.transform.translation.x = position.x;
    tf.transform.translation.y = position.y;
    tf.transform.translation.z = position.z;

    tf.transform.rotation = orientation;

    if (type == FrameType::STATIC)
    {
        tf_static_broadcaster_->sendTransform(tf);
    }
    else
    {
        tf_broadcaster_->sendTransform(tf);
    }
}

void TFProcessor::PublishFrame(
    const rclcpp::Time& stamp,
    const std::string& parent_frame,
    const std::string& child_frame,
    const geometry_msgs::msg::Point& position,
    double roll,
    double pitch,
    double yaw,
    FrameType type)
{
    PublishFrame(
        stamp,
        parent_frame,
        child_frame,
        position,
        RPYtoQuaternion(roll, pitch, yaw),
        type);
}

void TFProcessor::PublishFrame(
    const rclcpp::Time& stamp,
    const std::string& parent_frame,
    const std::string& child_frame,
    const geometry_msgs::msg::Pose& pose,
    FrameType type)
{
    PublishFrame(stamp, parent_frame, child_frame, pose.position, pose.orientation, type);
}

geometry_msgs::msg::Quaternion TFProcessor::RPYtoQuaternion(double roll,double pitch,double yaw)
{
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    return tf2::toMsg(q);
}

}  // namespace rm_auto_aim
