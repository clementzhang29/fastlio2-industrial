#!/usr/bin/env python3
"""Manual ROS 2 gripper control using the verified channel mapping."""
import sys
import time

import rclpy
from mavros_msgs.msg import ActuatorControl
from rclpy.node import Node


class Gripper(Node):
    def __init__(self):
        super().__init__("gripper_ctl")
        self.pub = self.create_publisher(ActuatorControl, "/mavros/actuator_control", 10)

    def send(self, ch7: float, ch8: float) -> None:
        msg = ActuatorControl()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.group_mix = 0
        msg.controls = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, float(ch7), float(ch8)]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = Gripper()
    action = (sys.argv[1].lower() if len(sys.argv) > 1 else "open")
    values = {"open": (1.0, 0.0), "close": (0.0, 1.0), "on": (1.0, 1.0), "off": (0.0, 0.0)}
    if action not in values:
        raise SystemExit("usage: gripper_ctl.py open|close|on|off")
    try:
        end = time.monotonic() + 2.0
        while time.monotonic() < end and rclpy.ok():
            node.send(*values[action])
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
