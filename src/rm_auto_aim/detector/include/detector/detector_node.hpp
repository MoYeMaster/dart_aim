#ifndef DETECTOR__DETECTOR_NODE_HPP_
#define DETECTOR__DETECTOR_NODE_HPP_

#include <image_transport/image_transport.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/header.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/exceptions.hpp"

#include <memory>
#include <string>
#include <vector>

#include "auto_aim_interfaces/msg/dart_states.hpp"
#include "auto_aim_interfaces/msg/debug_lights.hpp"
#include "auto_aim_interfaces/msg/lights.hpp"
#include "detector/ballistics.hpp"
#include "detector/detector.hpp"
#include "detector/pnp.hpp"
#include "detector/yolo_detector.hpp"

namespace rm_auto_aim
{

class DetectorNode : public rclcpp::Node
{
public:
  explicit DetectorNode(const rclcpp::NodeOptions & options);

private:
  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & image_msg);
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & camera_info_msg);
  void stateCallback(const std_msgs::msg::Float32 & state_msg);

  Detector::Params declareDetectorParams();
  BallisticParams declareBallisticParams();
  std::size_t selectBaseLight(const std::vector<BaseLight> & detections) const;
  bool estimateLight(const BaseLight & detection, PnpResult & result) const;
  void publishLightMessages(
    const std_msgs::msg::Header & header, const std::vector<BaseLight> & detections,
    const geometry_msgs::msg::PointStamped * transformed_point);
  void publishDartStates(
    const cv::Mat & detector_image, const std::vector<BaseLight> & detections,
    std::size_t selected_index,
    const geometry_msgs::msg::PointStamped * transformed_point);
  void publishResultImage(
    const cv::Mat & detector_image, const std_msgs::msg::Header & header,
    const std::vector<BaseLight> & detections, std::size_t selected_index);
  bool tf2Transform(
    const BaseLight & detection, const rclcpp::Time & stamp,
    geometry_msgs::msg::PointStamped & transformed_point);

  Detector detector_;
  PnpSolver pnp_solver_;
  BallisticCalculator ballistic_calculator_;
  std::unique_ptr<YoloDetector> yolo_detector_;
  bool use_yolo_ = false;

  double physical_diameter_m_ = 0.055;
  double expected_distance_m_ = 25.0;
  double expected_diameter_tolerance_ = 0.60;
  double middle_error_ratio_ = 0.03;
  double fx_ = 0.0;
  double fy_ = 0.0;
  double cx_ = 0.0;
  double cy_ = 0.0;
  bool camera_info_received_ = false;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr state_sub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::DebugLights>::SharedPtr debug_lights_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Lights>::SharedPtr lights_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::DartStates>::SharedPtr dart_states_pub_;
  image_transport::Publisher result_image_pub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

};

}  // namespace rm_auto_aim

#endif  // DETECTOR__DETECTOR_NODE_HPP_
