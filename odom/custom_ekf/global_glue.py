"""the part of the global ekf node that doesn't need ros

same idea as ros_glue.py. everything that decides what the filter does is in
here and nothing imports rclpy, so we can test it on the mac. ekf_global_node.py
just turns ros messages into calls to this.

two things go in:
  odom: /odometry/local, in the odom frame. gives the filter our speed and
        turn rate, and gives us odom_T_base so we can work out map to odom
  gps: a gps fix that's already been turned into map x, y (and a std)

what comes out is the filter's map_T_base and the map to odom transform, which
is what ekf_global is supposed to publish. same rule as lesson 2:
map_T_base = map_T_odom * odom_T_base
"""
import numpy as np

from ekf import wrap_angle, IX, IY, ITH, IV, IW
from ekf_global import GlobalEKF, map_to_odom


# gps to map frame

def utm_to_map(easting, northing, e0, n0, yaw_enu):
    """turn a utm point into map x, y.

    gps_static_transform puts the map origin at the datum (e0, n0) and rotates
    it by yaw_enu. its _map_pose_to_utm does utm_delta = R(yaw_enu) * map_xy,
    so to go from utm back to the map we undo that rotation, R(-yaw_enu)
    """
    dx, dy = easting - e0, northing - n0
    c, s = np.cos(yaw_enu), np.sin(yaw_enu)
    return c * dx + s * dy, -s * dx + c * dy


def latlon_to_map(lat, lon, e0, n0, yaw_enu, zone=None):
    """lat and lon to map x, y. needs the utm package (the sim container has it,
    gps_static_transform uses it too). force_zone_number keeps every fix in the
    datum's zone so nothing jumps if we're near the edge of a zone"""
    import utm
    if zone is None:
        e, n, _, _ = utm.from_latlon(lat, lon)
    else:
        e, n, _, _ = utm.from_latlon(lat, lon, force_zone_number=zone)
    return utm_to_map(e, n, e0, n0, yaw_enu)


def pick_zone(lat, lon, e0, n0, yaw_enu):
    """which utm zone the datum was made in. we aren't told, so try the fix's own
    zone and the two next to it and keep the one that lands the fix closest to the
    map origin. near a zone edge the fix can be in the next zone over, and using that
    one would put us hundreds of km off"""
    import utm
    z0 = utm.from_latlon(lat, lon)[2]
    best = None
    for z in {(z0 - 2) % 60 + 1, z0, z0 % 60 + 1}:
        x, y = latlon_to_map(lat, lon, e0, n0, yaw_enu, z)
        d = float(np.hypot(x, y))
        if best is None or d < best[0]:
            best = (d, z)
    return best[1]


def std_from_cov(position_covariance, default_std=5.0, min_std=0.5):
    """gps std in meters from the covariance on a NavSatFix (3x3, row by row).
    if the covariance is missing or zero we use default_std. a zero covariance
    would mean trust gps completely, which is the jitter problem gps_cov_relay.py
    warns about, so there's a minimum too"""
    var = 0.5 * (position_covariance[0] + position_covariance[4])
    if not np.isfinite(var) or var <= 0:
        return default_std
    return max(float(np.sqrt(var)), min_std)


def std_from_pose_cov(pose_covariance, default_std=5.0, min_std=0.5):
    """same as std_from_cov but for an Odometry message (what navsat_transform
    publishes on /odometry/gps). the pose covariance is 6x6 row by row, so x is
    index 0 and y is index 7. same zero covariance rule and same minimum"""
    var = 0.5 * (pose_covariance[0] + pose_covariance[7])
    if not np.isfinite(var) or var <= 0:
        return default_std
    return max(float(np.sqrt(var)), min_std)


# the runner

class GlobalRunner:
    """gives the global filter one message at a time

    handle_odom(t, x, y, yaw, v, w) returns True if the state changed
    handle_gps(t, x_map, y_map, std) returns True if the fix was used (not gated out)
    """

    def __init__(self, Q, P0_yaw=0.5, R_v=0.05, R_w=0.05, max_dt=1.0,
                 init_pos_std=5.0, w_from_pose=True):
        self.Q = np.asarray(Q)
        # the w in /odometry/local does not match its own yaw (see gps1 bag), so by
        # default we get w from how much the odom yaw changed between messages
        self.w_from_pose = w_from_pose
        self.prev_odom = None           # (t, yaw) of the last odom message
        self.P0_yaw = P0_yaw            # how unsure we are about the map yaw at the start
        self.R2 = np.diag([R_v ** 2, R_w ** 2])
        self.max_dt = max_dt
        self.init_pos_std = init_pos_std
        self.g = None                   # the GlobalEKF, made when the first odom message shows up
        self.t = None
        self.odom_T_base = None         # latest odom pose (x, y, yaw)
        self.dropped = 0

    def _advance(self, t):
        # move the filter up to time t. returns False if t is older than the filter
        dt = t - self.t
        if dt < 0:
            self.dropped += 1
            return False
        if dt > 0:
            self.g.predict(min(dt, self.max_dt))
            self.t = t
        return True

    def handle_odom(self, t, x, y, yaw, v, w):
        self.odom_T_base = np.array([x, y, yaw])
        prev = self.prev_odom
        self.prev_odom = (t, yaw)
        if self.w_from_pose and prev is not None and t > prev[0]:
            d = (yaw - prev[1] + np.pi) % (2 * np.pi) - np.pi
            w = d / (t - prev[0])
        if self.g is None:
            # start with map the same as odom (gps_static_transform puts the map
            # origin at the datum with x along the starting heading), but say we're
            # unsure about position (gps isn't exact) and heading
            P0 = np.diag([self.init_pos_std ** 2, self.init_pos_std ** 2, self.P0_yaw,
                          0.5, 0.5])
            self.g = GlobalEKF(np.array([x, y, yaw, v, w]), P0, self.Q)
            self.t = t
            return True
        if not self._advance(t):
            return False
        self.g.update_velocity(v, w, self.R2)
        return True

    def handle_gps(self, t, x_map, y_map, std):
        if self.g is None:
            return False                # no odom yet so nothing to correct
        if not self._advance(t):
            return False
        return self.g.update_gps(x_map, y_map, std)

    @property
    def map_T_base(self):
        return None if self.g is None else np.array(
            [self.g.f.x[IX], self.g.f.x[IY], wrap_angle(self.g.f.x[ITH])])

    @property
    def map_T_odom(self):
        if self.g is None or self.odom_T_base is None:
            return None
        return map_to_odom(self.map_T_base, self.odom_T_base)