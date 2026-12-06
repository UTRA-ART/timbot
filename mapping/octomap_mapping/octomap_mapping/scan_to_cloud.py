import rclpy
import math

from rclpy.node import Node

from sensor_msgs.msg import LaserScan, PointCloud2
from laser_geometry import LaserProjection


class ScanToCloud(Node):

    def __init__(self):
        super().__init__('scan_to_cloud')

        # LaserScan -> PointCloud2 converter
        self.projector = LaserProjection()

        self.lower_subscription = self.create_subscription(
            LaserScan,
            '/scan_lower',
            self.scan_callback,
            10
        )

        self.upper_subscription = self.create_subscription(
            LaserScan,
            '/scan_upper',
            self.scan_callback,
            10
        )

        self.publisher = self.create_publisher(
            PointCloud2,
            '/octomap/points',
            10
        )

        self.get_logger().info('ScanToCloud node started')

    def scan_callback(self, scan_msg):
        if scan_msg.header.frame_id == 'bottom_lidar_link':
            for i in range(len(scan_msg.ranges)):
                angle = scan_msg.angle_min + i * scan_msg.angle_increment

                if abs(angle) > math.pi / 2:
                    scan_msg.ranges[i] = float('nan')

        cloud_msg = self.projector.projectLaser(scan_msg)

        self.publisher.publish(cloud_msg)


def main(args=None):
    rclpy.init(args=args)

    node = ScanToCloud()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
