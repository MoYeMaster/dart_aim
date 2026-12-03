from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    serial_driver_node = Node(
        package="rm_serial_driver",
        executable="rm_serial_driver_node",
        name="rm_serial_driver",
        output="screen",
        parameters=[
            {
                "device_name": LaunchConfiguration("serial_device"),
                "baud_rate": LaunchConfiguration("serial_baud_rate"),
                "flow_control": LaunchConfiguration("serial_flow_control"),
                "parity": LaunchConfiguration("serial_parity"),
                "dart_states_topic": "detector/dart_states",
                "stop_bits": ParameterValue(
                    LaunchConfiguration("serial_stop_bits"), value_type=str
                ),
            }
        ],
        arguments=[
            "--ros-args",
            "--log-level",
            ["rm_serial_driver:=", LaunchConfiguration("serial_log_level")],
        ],
    )
    serial_test_publisher_node = Node(
        package="rm_vision_bringup",
        executable="serial_test_publisher.py",
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("serial_device", default_value="/dev/ttyACM0"),
            DeclareLaunchArgument("serial_baud_rate", default_value="115200"),
            DeclareLaunchArgument("serial_flow_control", default_value="none"),
            DeclareLaunchArgument("serial_parity", default_value="none"),
            DeclareLaunchArgument("serial_stop_bits", default_value="1"),
            DeclareLaunchArgument("serial_log_level", default_value="info"),
            PushRosNamespace("dart"),
            serial_driver_node,
            serial_test_publisher_node,
        ]
    )
