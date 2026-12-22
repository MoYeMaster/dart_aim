cmake_minimum_required(VERSION 3.8)
project(detector)

# Export compile commands for clangd / VSCode (must be set before add_library)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(onnxruntime_vendor QUIET)
find_package(OpenVINO QUIET)
if(NOT onnxruntime_vendor_FOUND AND NOT OpenVINO_FOUND)
  message(FATAL_ERROR "detector requires either onnxruntime_vendor or OpenVINO")
endif()
find_package(OpenCV REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(auto_aim_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/detector.cpp
  src/detector_node.cpp
  src/pnp.cpp
  src/ballistics.cpp
  src/yolo_detector.cpp
  src/tf2.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
  auto_aim_interfaces
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  ament_index_cpp
)

target_link_libraries(${PROJECT_NAME}
  ${OpenCV_LIBS}
)

if(onnxruntime_vendor_FOUND)
  target_compile_definitions(${PROJECT_NAME} PUBLIC DETECTOR_HAS_ONNXRUNTIME)
  target_link_libraries(${PROJECT_NAME} onnxruntime::onnxruntime)
  message(STATUS "ONNX Runtime backend enabled")
else()
  message(STATUS "ONNX Runtime backend disabled (onnxruntime_vendor not found)")
endif()

if(OpenVINO_FOUND)
  target_compile_definitions(${PROJECT_NAME} PUBLIC DETECTOR_HAS_OPENVINO)
  target_link_libraries(${PROJECT_NAME} openvino::runtime openvino::frontend::onnx)
  message(STATUS "OpenVINO backend enabled")
else()
  message(STATUS "OpenVINO backend disabled (OpenVINO not found)")
endif()

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "rm_auto_aim::DetectorNode"
  EXECUTABLE detector_node
)


install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY models/
  DESTINATION share/${PROJECT_NAME}/models
  PATTERN "*:Zone.Identifier" EXCLUDE
)

ament_export_dependencies(
  OpenCV
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
  auto_aim_interfaces
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  ament_index_cpp
)
if(onnxruntime_vendor_FOUND)
  ament_export_dependencies(onnxruntime_vendor)
endif()
if(OpenVINO_FOUND)
  ament_export_dependencies(OpenVINO)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_package()
