#!/usr/bin/env python3
"""
FAST-LIO -> PX4 桥接节点 (ROS2 Humble)

订阅: /fastlio2/lio_odom      (nav_msgs/Odometry, ENU 约定)
发布: /fmu/in/vehicle_visual_odometry  (px4_msgs/VehicleOdometry, NED 约定)

说明: PX4 1.15+ 把 VehicleMocapOdometry/VehicleVisualOdometry 合并为
VehicleOdometry 消息(话题名保留旧名)。官方 dds_topics.yaml 中
/fmu/in/vehicle_visual_odometry 的类型就是 px4_msgs::msg::VehicleOdometry。

坐标系转换(ENU -> NED):
  位置: p_ned = R_enu2ned * p_enu,  R_enu2ned = [[0,1,0],[1,0,0],[0,0,-1]]
  姿态: q_ned = q_enu2ned ⊗ q_enu,  q_enu2ned = (w=0, x=√2/2, y=√2/2, z=0)
  速度: v_ned = R_enu2ned * v_enu (FAST-LIO 有输出时才转换)

约定说明:
  - FAST-LIO 世界系原点(启动点)视为 PX4 的 NED 原点;
    启动时雷达前方视为"北"(NED x)。室内无磁罗盘场景的标准近似。
  - 若需要真北对齐,后续可扩展 yaw_offset 参数。
  - PX4 的 VehicleMocapOdometry.q 字段顺序为 [w, x, y, z]。

运行: ros2 run fastlio2_px4_bridge bridge_node
"""
import numpy as np

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry

# ENU -> NED 旋转矩阵(把 ENU 系向量变换到 NED 系)
R_ENU2NED = np.array([[0.0, 1.0, 0.0],
                      [1.0, 0.0, 0.0],
                      [0.0, 0.0, -1.0]], dtype=np.float64)

# R_ENU2NED 对应的四元数 (w, x, y, z)
Q_ENU2NED = (0.0, np.sqrt(2.0) / 2.0, np.sqrt(2.0) / 2.0, 0.0)


def qmul(a, b):
    """四元数乘法 Hamilton 积, 输入输出均为 (w, x, y, z)"""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


class Fastlio2Px4Bridge(Node):
    def __init__(self):
        super().__init__('fastlio2_px4_bridge')
        self.pub = self.create_publisher(
            VehicleOdometry, '/fmu/in/vehicle_visual_odometry', 10)
        self.sub = self.create_subscription(
            Odometry, '/fastlio2/lio_odom', self.cb, 10)
        self.get_logger().info(
            'bridge started: /fastlio2/lio_odom (ENU) -> '
            '/fmu/in/vehicle_mocap_odometry (NED)')

    def cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation  # ROS 约定 (w, x, y, z)

        # 位置 ENU -> NED
        pn = R_ENU2NED @ np.array([p.x, p.y, p.z], dtype=np.float64)

        # 姿态 ENU -> NED
        qn = qmul(Q_ENU2NED, (q.w, q.x, q.y, q.z))

        # 速度(FAST-LIO 若未填充则为 0,不影响 EKF 位置融合)
        v = msg.twist.twist.linear
        vn = R_ENU2NED @ np.array([v.x, v.y, v.z], dtype=np.float64)

        out = VehicleOdometry()
        out.timestamp = int(self.get_clock().now().nanoseconds / 1000)  # us
        out.timestamp_sample = int(
            msg.header.stamp.sec * 1_000_000 + msg.header.stamp.nanosec / 1_000)
        out.pose_frame = VehicleOdometry.POSE_FRAME_NED
        out.position = [float(pn[0]), float(pn[1]), float(pn[2])]
        out.q = [float(qn[0]), float(qn[1]), float(qn[2]), float(qn[3])]  # wxyz
        out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
        out.velocity = [float(vn[0]), float(vn[1]), float(vn[2])]
        out.quality = 1
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = Fastlio2Px4Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
