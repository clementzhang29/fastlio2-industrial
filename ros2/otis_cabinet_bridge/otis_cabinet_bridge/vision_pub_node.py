"""Publish Fast-LIO odometry as MAVROS external vision pose."""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


def quaternion_to_euler(w: float, x: float, y: float, z: float):
    sr = 2.0 * (w * x + y * z)
    cr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sr, cr)
    sp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sp)
    sy = 2.0 * (w * z + x * y)
    cy = 1.0 - 2.0 * (y * y + z * z)
    return roll, pitch, math.atan2(sy, cy)


def euler_to_quaternion(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


class VisionPoseNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_pub_node")
        self.declare_parameter("source_topic", "/fastlio2/lio_odom")
        self.declare_parameter("output_topic", "/mavros/vision_pose/pose")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("max_position_m", 50.0)
        self.declare_parameter("x_sign", -1.0)
        self.declare_parameter("y_sign", 1.0)
        self.declare_parameter("yaw_sign", 1.0)
        source = str(self.get_parameter("source_topic").value)
        output = str(self.get_parameter("output_topic").value)
        self.max_position = float(self.get_parameter("max_position_m").value)
        self.x_sign = float(self.get_parameter("x_sign").value)
        self.y_sign = float(self.get_parameter("y_sign").value)
        self.yaw_sign = float(self.get_parameter("yaw_sign").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.publisher = self.create_publisher(PoseStamped, output, 10)
        self.create_subscription(Odometry, source, self._callback, 10)
        self.get_logger().info(
            f"vision pose {source} -> {output}, signs=({self.x_sign:g},{self.y_sign:g},{self.yaw_sign:g})"
        )

    def _callback(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        values = [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
        if not all(math.isfinite(float(v)) for v in values):
            return
        if max(abs(float(p.x)), abs(float(p.y)), abs(float(p.z))) > self.max_position:
            return
        roll, pitch, yaw = quaternion_to_euler(float(q.w), float(q.x), float(q.y), float(q.z))
        qw, qx, qy, qz = euler_to_quaternion(roll, pitch, self.yaw_sign * yaw)
        out = PoseStamped()
        out.header = msg.header
        out.header.frame_id = self.frame_id
        out.pose.position.x = self.x_sign * float(p.y)
        out.pose.position.y = self.y_sign * float(p.x)
        out.pose.position.z = float(p.z)
        out.pose.orientation.w = qw
        out.pose.orientation.x = qx
        out.pose.orientation.y = qy
        out.pose.orientation.z = qz
        self.publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = VisionPoseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
