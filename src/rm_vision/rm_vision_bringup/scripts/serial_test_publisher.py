#!/usr/bin/env python3

import rclpy
from auto_aim_interfaces.msg import DartStates, Light, Lights
from geometry_msgs.msg import Point
from rclpy.node import Node


class SerialTestPublisher(Node):
    def __init__(self):
        super().__init__("serial_test_publisher")
        self.dart_states_publisher = self.create_publisher(
            DartStates, "detector/dart_states", 10
        )
        self.lights_publisher = self.create_publisher(
            Lights, "tracker/filtered_lights", 10
        )
        self.create_timer(1.0, self.publish_test_data)
        self.get_logger().info(
            "Publishing fixed serial test data every 1 second: dyaw=0, x=0, y=0, z=0"
        )

    def publish_test_data(self):
        dart_states = DartStates()
        dart_states.dyaw = 67.91
        self.dart_states_publisher.publish(dart_states)

        light = Light()
        light.pose.position = Point(x=0.0, y=0.0, z=0.0)
        lights = Lights()
        lights.header.stamp = self.get_clock().now().to_msg()
        lights.header.frame_id = "serial_test"
        lights.lights = [light]
        self.lights_publisher.publish(lights)


def main(args=None):
    rclpy.init(args=args)
    node = SerialTestPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
