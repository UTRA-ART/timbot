#!/usr/bin/env python3
"""our local EKF as a ROS 2 node (the replacement for ekf_local, still being tested)

subscribes: /wheel_odom (Odometry), /imu/data (Imu)
publishes:  /odometry/local_py (Odometry) and, only if publish_tf is true, odom to base_link

safe by default: it publishes on /odometry/local_py (not /odometry/local) and
does NOT publish the TF, so it can run next to the real ekf_local without
fighting it. we can compare the two in Foxglove. to replace ekf_local later:
turn ekf_local off, set output_topic:=/odometry/local publish_tf:=true

run (inside the container, ROS sourced, files in the same folder):
    python3 ekf_local_node.py --ros-args -p use_sim_time:=true
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

from ros_glue import FilterRunner, ros_covariances, yaw_from_quat, quat_from_yaw, IX, IY, ITH, IV, IW


class EkfLocalNode(Node):
    def __init__(self):
        super().__init__('ekf_local_py')
        # use_sim_time is declared by rclpy itself, so -p use_sim_time:=true works

        # parameters, we can tune these from the command line with no code edits
        self.declare_parameter('wheel_topic', '/wheel_odom')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('output_topic', '/odometry/local_py')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', False)
        # Q is per second, one number per state [x, y, theta, v, omega]
        self.declare_parameter('q_diag', [1e-3, 1e-3, 1e-3, 1e-1, 1e-1])
        self.declare_parameter('p0_diag', [0.1, 0.1, 0.1, 0.5, 0.5])
        self.declare_parameter('r_wheel_pose_std', [0.05, 0.05, 0.05])   # x, y, yaw
        self.declare_parameter('r_wheel_v_std', 0.05)
        self.declare_parameter('r_gyro_std', 0.02)

        g = self.get_parameter
        self.odom_frame = g('odom_frame').value
        self.base_frame = g('base_frame').value
        self.publish_tf = g('publish_tf').value

        self.runner = FilterRunner(
            Q=np.diag(g('q_diag').value),
            P0=np.diag(g('p0_diag').value),
            R_pose=np.diag(np.square(g('r_wheel_pose_std').value)),
            R_v=g('r_wheel_v_std').value ** 2,
            R_gyro=g('r_gyro_std').value ** 2,
        )

        # sensor-data QoS = best effort: it can still receive from reliable
        # publishers, so it works whichever way the sim/bridge publishes
        self.create_subscription(Odometry, g('wheel_topic').value, self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(Imu, g('imu_topic').value, self.on_imu, qos_profile_sensor_data)
        self.pub = self.create_publisher(Odometry, g('output_topic').value, 10)
        self.tf_br = TransformBroadcaster(self) if self.publish_tf else None
        self.get_logger().info(f"ekf_local_py up. publish_tf={self.publish_tf}, "
                               f"output={g('output_topic').value}")

    @staticmethod
    def stamp_to_sec(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def on_wheel(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        t = self.stamp_to_sec(msg.header.stamp)
        if self.runner.handle(t, 'wheel', (p.x, p.y, yaw, msg.twist.twist.linear.x)):
            self.publish(msg.header.stamp)   # publish after each wheel message (~30 Hz)

    def on_imu(self, msg):
        t = self.stamp_to_sec(msg.header.stamp)
        self.runner.handle(t, 'imu', (msg.angular_velocity.z,))

    def publish(self, stamp):
        x, P = self.runner.x, self.runner.P
        pose_cov, twist_cov = ros_covariances(P)

        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.base_frame
        out.pose.pose.position.x = float(x[IX])
        out.pose.pose.position.y = float(x[IY])
        qx, qy, qz, qw = quat_from_yaw(x[ITH])
        out.pose.pose.orientation.x, out.pose.pose.orientation.y = qx, qy
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = qz, qw
        out.pose.covariance = pose_cov
        out.twist.twist.linear.x = float(x[IV])     # speed is in the base frame
        out.twist.twist.angular.z = float(x[IW])
        out.twist.covariance = twist_cov
        self.pub.publish(out)

        if self.tf_br is not None:                   # odom to base_link
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = float(x[IX])
            t.transform.translation.y = float(x[IY])
            t.transform.rotation.x, t.transform.rotation.y = qx, qy
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            self.tf_br.sendTransform(t)


def main():
    rclpy.init()
    node = EkfLocalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():          # ctrl+c can already shut rclpy down, and shutting it down twice errors
        rclpy.shutdown()


if __name__ == '__main__':
    main()
