from datetime import datetime
from pathlib import Path
from uuid import uuid4

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def start_recorder(context):
    bag_dir = Path(LaunchConfiguration("bag_dir").perform(context)).expanduser().resolve()
    bag_dir.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    bag_path = bag_dir / f"camera_{timestamp}_{uuid4().hex[:8]}"

    return [
        ExecuteProcess(
            cmd=[
                "ros2", "bag", "record",
                "--output", str(bag_path),
                "--storage", "mcap",
                "--storage-preset-profile", "zstd_fast",
                "--max-bag-size", "1073741824",
                "--disable-keyboard-controls",
                "--topics",
                "/dart/image_raw",
                "/dart/camera_info",
                "/dart/detector/result_image",
                "/dart/detector/debug_lights",
                "/dart/detector/lights",
            ],
            name="auto_record",
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "bag_dir",
            default_value="rosbag/bags",
            description="Parent directory for timestamped bag directories",
        ),
        OpaqueFunction(function=start_recorder),
    ])
