#!/usr/bin/env python3
"""Broadcasts TF (odom -> base_footprint) and wheel /joint_states from /odom."""

import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster


class OdomToTfNode(Node):
    def __init__(self):
        super().__init__('odom_to_tf_node')
        self.declare_parameter('wheel_radius', 0.0325)
        self.declare_parameter('wheel_separation', 0.1796)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_sep = float(self.get_parameter('wheel_separation').value)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, 20)

        self.last_stamp = None
        self.last_tf_ns = -1
        self.left_pos = 0.0
        self.right_pos = 0.0

    def on_odom(self, msg: Odometry):
        stamp = msg.header.stamp
        # Neu ESP32 chua kip sync epoch o goi dau tien (sec < nam 2001), dung tam gio PC
        if stamp.sec < 1000000000:
            stamp = self.get_clock().now().to_msg()

        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        # Tranh canh bao TF_REPEATED_DATA neu 2 goi trung timestamp
        if stamp_ns <= self.last_tf_ns:
            return
        self.last_tf_ns = stamp_ns

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = msg.header.frame_id or 'odom'
        t.child_frame_id = msg.child_frame_id or 'base_footprint'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)

        now_sec = stamp_ns * 1e-9
        if self.last_stamp is not None:
            dt = now_sec - self.last_stamp
            if 0.0 < dt < 0.5:
                vx = msg.twist.twist.linear.x
                vyaw = msg.twist.twist.angular.z
                v_l = vx - 0.5 * vyaw * self.wheel_sep
                v_r = vx + 0.5 * vyaw * self.wheel_sep
                self.left_pos = (self.left_pos + (v_l / self.wheel_radius) * dt) % (2.0 * math.pi)
                self.right_pos = (self.right_pos + (v_r / self.wheel_radius) * dt) % (2.0 * math.pi)
        self.last_stamp = now_sec

        js = JointState()
        js.header.stamp = stamp
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [self.left_pos, self.right_pos]
        self.joint_pub.publish(js)


def main():
    rclpy.init()
    node = OdomToTfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
