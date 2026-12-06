#!/usr/bin/env python3
"""Sim only (localization: ground_truth): publish Gazebo's true robot pose as perfect odometry.

Reads Gazebo's model poses (/world/default/dynamic_pose/info, bridged by odom_state.launch.py) and
publishes the robot's as TF odom -> base_link and /odometry/local, relative to the spawn pose
(map = odom = spawn pose, as with Cartographer).
"""
import math
from collections import deque

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
import tf2_ros

VEL_WINDOW = 0.1  # s of sim time the velocity is averaged over


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class GroundTruthOdom(Node):
    def __init__(self):
        super().__init__('ground_truth_odom')
        any_type = ParameterDescriptor(dynamic_typing=True)  # the launch passes the spawn pose as strings
        self.spawn_x, self.spawn_y, spawn_yaw = (float(self.declare_parameter(n, 0.0, any_type).value)
                                                for n in ('spawn_x', 'spawn_y', 'spawn_yaw'))
        self.inv_spawn_q = (0.0, 0.0, math.sin(-spawn_yaw / 2), math.cos(-spawn_yaw / 2))
        self.cos_s, self.sin_s = math.cos(-spawn_yaw), math.sin(-spawn_yaw)
        self.history = deque()  # (t, x, y, yaw), for the velocity
        self.tf_pub = tf2_ros.TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odometry/local', 10)
        self.create_subscription(TFMessage, '/world/default/dynamic_pose/info', self.on_poses, 10)
        self.get_logger().info(f'Ground-truth localization, map = spawn pose '
                               f'({self.spawn_x}, {self.spawn_y}, yaw {spawn_yaw})')

    def on_poses(self, msg):
        tr = next((t for t in msg.transforms if t.child_frame_id == 'timbot'), None)
        if tr is None:
            return
        # Gazebo world -> spawn frame
        p, q = tr.transform.translation, tr.transform.rotation
        dx, dy = p.x - self.spawn_x, p.y - self.spawn_y
        x, y, z = self.cos_s * dx - self.sin_s * dy, self.sin_s * dx + self.cos_s * dy, p.z
        qo = quat_mul(self.inv_spawn_q, (q.x, q.y, q.z, q.w))
        yaw = yaw_of(qo)
        now = self.get_clock().now()  # the bridged poses aren't stamped
        t = now.nanoseconds * 1e-9

        # Body-frame velocity over the last VEL_WINDOW s
        if self.history and t <= self.history[-1][0]:
            if t > self.history[-1][0] - 1.0:
                return  # same sim step again
            self.history.clear()  # sim time went backwards (world reset)
        self.history.append((t, x, y, yaw))
        while len(self.history) > 2 and t - self.history[1][0] >= VEL_WINDOW:
            self.history.popleft()
        t0, x0, y0, yaw0 = self.history[0]
        vx = vy = wz = 0.0
        if t > t0:
            wx, wy = (x - x0) / (t - t0), (y - y0) / (t - t0)
            vx, vy = math.cos(yaw) * wx + math.sin(yaw) * wy, -math.sin(yaw) * wx + math.cos(yaw) * wy
            wz = math.remainder(yaw - yaw0, 2 * math.pi) / (t - t0)

        od = Odometry()
        od.header.stamp = now.to_msg()
        od.header.frame_id, od.child_frame_id = 'odom', 'base_link'
        pose = od.pose.pose
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = qo
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.angular.z = vx, vy, wz
        for i in range(6):  # exact, but not zero (some consumers treat 0 as "unknown")
            od.pose.covariance[i * 7] = od.twist.covariance[i * 7] = 1e-6
        self.odom_pub.publish(od)

        ts = TransformStamped()
        ts.header, ts.child_frame_id = od.header, od.child_frame_id
        ts.transform.translation.x, ts.transform.translation.y, ts.transform.translation.z = x, y, z
        ts.transform.rotation = pose.orientation
        self.tf_pub.sendTransform(ts)


def main():
    rclpy.init()
    node = GroundTruthOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
