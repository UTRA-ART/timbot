"""the ROS-free part of the local EKF node

everything that decides what the filter does lives here, with no rclpy imports,
so we can test it on a laptop. ekf_local_node.py is just a thin shell that
turns ROS messages into calls to this.
"""
import numpy as np

try:                                   # our file might be called local.py or ekf.py
    from local import PlanarEKF, IX, IY, ITH, IV, IW, STATE_DIM
except ImportError:
    from ekf import PlanarEKF, IX, IY, ITH, IV, IW, STATE_DIM


def yaw_from_quat(x, y, z, w):
    # ROS gives orientation as a quaternion; the planar filter only needs yaw
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def quat_from_yaw(yaw):
    # the other way, yaw to quaternion (x, y, z, w) for publishing
    return 0.0, 0.0, float(np.sin(yaw / 2)), float(np.cos(yaw / 2))


UNKNOWN = 1e6   # variance to use for things we don't estimate (z, roll, pitch)


def ros_covariances(P):
    """turn our 5x5 P into the two 6x6 covariances an Odometry message wants

    ROS pose order is [x, y, z, roll, pitch, yaw] and twist order is
    [vx, vy, vz, wx, wy, wz]. we only estimate x, y, yaw, v (forward speed) and
    omega (yaw rate), so those go in the right slots (row-major, 36 numbers)
    and everything we don't estimate gets a huge variance = "no idea"
    """
    pose = np.zeros((6, 6))
    twist = np.zeros((6, 6))
    for i in (2, 3, 4):                 # z, roll, pitch
        pose[i, i] = UNKNOWN
    for i in (1, 2, 3, 4):              # twist: vy, vz, wx, wy aren't estimated
        twist[i, i] = UNKNOWN
    # pose: x=0, y=1, yaw=5
    idx_pose = {0: IX, 1: IY, 5: ITH}
    for a, sa in idx_pose.items():
        for b, sb in idx_pose.items():
            pose[a, b] = P[sa, sb]
    # twist: forward speed=0, yaw rate=5
    idx_twist = {0: IV, 5: IW}
    for a, sa in idx_twist.items():
        for b, sb in idx_twist.items():
            twist[a, b] = P[sa, sb]
    return pose.flatten().tolist(), twist.flatten().tolist()


class FilterRunner:
    """feeds messages to the filter one at a time (same logic as run_filter in
    replay_bag.py, but live: one message in, state out)

    handle(t, 'wheel', (x, y, yaw, v)) or handle(t, 'imu', (wz,))
    t = the message's header.stamp in seconds
    """

    def __init__(self, Q, P0, R_pose, R_v, R_gyro, max_dt=1.0):
        self.Q, self.P0 = np.asarray(Q), np.asarray(P0)
        self.R_pose, self.R_v, self.R_gyro = np.asarray(R_pose), R_v, R_gyro
        self.max_dt = max_dt
        self.ekf = None      # made when the first wheel message arrives
        self.t = None        # time the filter has been brought up to
        self.dropped = 0     # how many late messages we threw away
        self.last_nis = None

    def handle(self, t, kind, d):
        """returns True if the filter state changed"""
        if self.ekf is None:
            # start at the first wheel pose (omega starts at 0), same as the replay
            if kind != 'wheel':
                return False
            self.ekf = PlanarEKF(np.array([d[0], d[1], d[2], d[3], 0.0]), self.P0, self.Q)
            self.t = t
            return True

        dt = t - self.t
        if dt < 0:                       # older than the filter: drop (lesson 5)
            self.dropped += 1
            return False
        dt = min(dt, self.max_dt)        # big gap in data: don't take one giant step
        self.ekf.predict(dt)
        self.t = t

        if kind == 'wheel':
            e, S = self.ekf.update_wheel_odom(d[:3], self.R_pose)
            self.last_nis = float(e @ np.linalg.inv(S) @ e)
            H = np.zeros((1, STATE_DIM))
            H[0, IV] = 1.0
            self.ekf.update([d[3]], H, np.array([[self.R_v]]))   # wheel odom speed
        else:
            self.ekf.update_gyro(d[0], self.R_gyro)              # imu turn rate
        return True

    @property
    def x(self):
        return self.ekf.x.copy()

    @property
    def P(self):
        return self.ekf.P.copy()
