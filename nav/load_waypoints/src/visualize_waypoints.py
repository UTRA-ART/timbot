"""Draw navigate_waypoints' GPS waypoints for Foxglove/RViz.

Publishes the waypoints as the robot will drive to them (after the utm -> map
transform, i.e. the exact goals sent to Nav2) on /waypoints, a latched
MarkerArray: spheres with "<order> <description>" labels joined by a line in
visiting order. The current goal is orange, finished ones grey, the rest blue.
"""
from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

CURRENT_RGBA = (1.0, 0.55, 0.0, 1.0)
REACHED_RGBA = (0.55, 0.55, 0.55, 1.0)
PENDING_RGBA = (0.2, 0.55, 1.0, 1.0)
LINE_RGBA = (0.2, 0.55, 1.0, 0.8)


class WaypointVisualizer:
    def __init__(self, node, topic='/waypoints'):
        self.pub = node.create_publisher(
            MarkerArray, topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pose_queue = []
        self.reverse = False
        self.current = None
        self.reached = set()  # pose_queue indices finished (reached or given up on) this run

    def set_waypoints(self, pose_queue, reverse=False):
        """pose_queue: [(PoseStamped, description)]; reverse: visited from the last index down."""
        self.pose_queue, self.reverse = pose_queue, reverse
        self.current, self.reached = None, set()
        self.publish()

    def set_current(self, idx):
        self.current = idx
        self.publish()

    def mark_reached(self, pose):
        """Mark the waypoint whose PoseStamped (the object from pose_queue) has finished."""
        for i, (p, _) in enumerate(self.pose_queue):
            if p is pose:
                self.reached.add(i)
                if self.current == i:
                    self.current = None
        self.publish()

    def publish(self):
        out = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        out.markers.append(clear)
        if not self.pose_queue:
            self.pub.publish(out)
            return
        frame = self.pose_queue[0][0].header.frame_id or 'map'
        order = list(range(len(self.pose_queue)))
        if self.reverse:
            order.reverse()

        def marker(kind, mid, rgba, x=0.0, y=0.0, z=0.0):
            m = Marker()
            m.header.frame_id, m.ns, m.id, m.type, m.action = frame, 'gps_waypoints', mid, kind, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            m.pose.orientation.w = 1.0
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            out.markers.append(m)
            return m

        for n, i in enumerate(order):
            pose, description = self.pose_queue[i]
            x, y = pose.pose.position.x, pose.pose.position.y
            if i == self.current:
                rgba = CURRENT_RGBA
            elif i in self.reached:
                rgba = REACHED_RGBA
            else:
                rgba = PENDING_RGBA
            ball = marker(Marker.SPHERE, 3 * i, rgba, x, y, 0.3)
            ball.scale.x = ball.scale.y = ball.scale.z = 0.5
            text = marker(Marker.TEXT_VIEW_FACING, 3 * i + 1, rgba, x, y, 1.1)
            text.scale.z = 0.45
            text.text = f"{n + 1} {description.split(' (')[0]}"
        line = marker(Marker.LINE_STRIP, 3 * len(self.pose_queue), LINE_RGBA, z=0.3)
        line.scale.x = 0.05
        for i in order:
            p = Point()
            p.x, p.y = self.pose_queue[i][0].pose.position.x, self.pose_queue[i][0].pose.position.y
            line.points.append(p)
        self.pub.publish(out)
