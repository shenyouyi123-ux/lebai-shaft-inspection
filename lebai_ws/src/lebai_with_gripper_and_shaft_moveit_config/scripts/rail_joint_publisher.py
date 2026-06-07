#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class RailJointPublisher(Node):
    def __init__(self):
        super().__init__("rail_joint_publisher")
        self.declare_parameter("rail_position", 0.18)
        self.pub = self.create_publisher(JointState, "/joint_states", 10)
        self.timer = self.create_timer(0.1, self.publish_rail_state)

    def publish_rail_state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["rail_joint"]
        msg.position = [self.get_parameter("rail_position").value]
        msg.velocity = [0.0]
        msg.effort = [0.0]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = RailJointPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
