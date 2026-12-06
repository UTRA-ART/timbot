"""replay a recorded bag through our EKF and see how it does

compares the filter's path against /odometry/local (what ekf_local made) and
against ground truth from gazebo, if the bag has it

run this INSIDE the sim container (needs rclpy / rosbag2_py):
    source /opt/ros/humble/setup.bash
    python3 replay_bag.py /ws/src/timbot/bags/loop_test

needs ekf.py (the filter) in the same folder
frames: everything is in the odom frame, which starts at the first wheel_odom
pose. ground truth gets lined up with it using its first sample
"""
import sys
import numpy as np
from ekf import PlanarEKF, IV, STATE_DIM

# noise settings. these are placeholders we picked, tune them (lesson 6)
# R = how noisy each sensor is, Q = how much our motion model can be off per second
R_WHEEL_POSE = np.diag([0.05**2, 0.05**2, 0.05**2])  # x, y, yaw (m, m, rad)
R_WHEEL_V = 0.05**2                                   # forward speed (m/s)
R_GYRO = 0.02**2                                      # yaw rate (rad/s)
Q = np.diag([1e-3, 1e-3, 1e-3, 1e-1, 1e-1])           # per second
P0 = np.diag([0.1, 0.1, 0.1, 0.5, 0.5])             # how unsure we are at the start


def yaw_from_quat(q):
    # ros gives orientation as a quaternion (x, y, z, w); the planar filter
    # only needs the yaw angle, so this pulls it out
    return np.arctan2(2 * (q[3] * q[2] + q[0] * q[1]),
                      1 - 2 * (q[1] ** 2 + q[2] ** 2))


def run_filter(events):
    """run the filter over a list of events sorted by time

    events: (t, kind, data)
        kind 'wheel': data = (x, y, yaw, v)
        kind 'imu': data = (wz,)
    returns (times, states, nis_list)
    """
    ekf, t_f = None, None
    times, states, nis = [], [], []
    for t, kind, d in events:
        if ekf is None:
            # start the filter at the first wheel_odom pose (omega starts at 0)
            if kind != 'wheel':
                continue
            x0 = np.array([d[0], d[1], d[2], d[3], 0.0])
            ekf, t_f = PlanarEKF(x0, P0, Q), t
            continue
        dt = t - t_f        # time since the filter was last brought up to date
        if dt < 0:          # message is older than the filter: just drop it (lesson 5, option 1)
            continue
        if dt > 1.0:        # big gap in the data: don't take one giant step, linearizing breaks
            dt = 1.0
        ekf.predict(dt)     # move the guess up to this message's time
        t_f = t
        if kind == 'wheel':
            e, S = ekf.update_wheel_odom(d[:3], R_WHEEL_POSE)
            nis.append(float(e @ np.linalg.inv(S) @ e))   # save NIS to check consistency later
            # wheel odom also reports speed, so use that too
            H = np.zeros((1, STATE_DIM)); H[0, IV] = 1.0
            ekf.update([d[3]], H, np.array([[R_WHEEL_V]]))
        else:
            ekf.update_gyro(d[0], R_GYRO)   # imu: turn rate
        times.append(t); states.append(ekf.x.copy())
    return np.array(times), np.array(states), np.array(nis)


def interp_xy(t_ref, t, xy):
    # resample a path at the times in t_ref so two paths can be compared point by point
    return np.c_[np.interp(t_ref, t, xy[:, 0]), np.interp(t_ref, t, xy[:, 1])]


def rmse(a, b):
    # root mean square distance between two paths (m)
    return float(np.sqrt(np.mean(np.sum((a - b) ** 2, axis=1))))


def report(times, states, nis, local, truth, raw=None, truth_yaw=None):
    # print the numbers that tell us if the filter is any good (lesson 6)
    est = states[:, :2]
    lt = lxy = None   # filled in below if the bag has /odometry/local
    print(f"filter updates: {len(times)}, duration {times[-1]-times[0]:.1f} s")
    path = np.sum(np.linalg.norm(np.diff(est, axis=0), axis=1))
    print(f"path length (est): {path:.2f} m")
    print(f"loop gap (end vs start, est): {np.linalg.norm(est[-1]-est[0]):.3f} m"
          " (meaningful only if you drove back to the start)")
    if len(nis):
        print(f"mean NIS (wheel pose, m=3): {nis.mean():.2f}   target ~3, "
              "above = overconfident")
    if local is not None:
        lt, lxy = local
        print(f"RMSE vs /odometry/local: {rmse(est, interp_xy(times, lt, lxy)):.3f} m"
              "  (agreement, NOT accuracy)")
    if truth is not None:
        tt, txy = truth
        print(f"RMSE vs ground truth:    {rmse(est, interp_xy(times, tt, txy)):.3f} m")
        # where does that error come from? compare against truth at the filter's times
        tr_at = interp_xy(times, tt, txy)
        err = np.linalg.norm(est - tr_at, axis=1)
        # compare path lengths at the SAME coarse resolution (every 0.5 s of sim time).
        # adding up all 17k tiny steps counts jitter as distance, so this is fairer
        tu = np.arange(times[0], times[-1], 0.5)
        est_u = interp_xy(tu, times, est)
        tru_u = interp_xy(tu, tt, txy)

        def plen(xy):
            return float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1)))

        msg = (f"path length @0.5s: est {plen(est_u):.2f} m, truth {plen(tru_u):.2f} m")
        if raw is not None:
            msg += f", raw wheel {plen(interp_xy(tu, raw[0], raw[1])):.2f} m"
        print(msg + f"   (est/truth = {plen(est_u) / max(plen(tru_u), 1e-9):.3f}; far from 1 = slip or scale error)")
        print(f"net displacement (start to end): est {np.linalg.norm(est_u[-1] - est_u[0]):.2f} m, "
              f"truth {np.linalg.norm(tru_u[-1] - tru_u[0]):.2f} m")
        # diagnostic: where are est and truth every 5 s? and do their time ranges line up?
        print(f"time span  est: {times[0]:.1f} to {times[-1]:.1f} s   truth: {tt[0]:.1f} to {tt[-1]:.1f} s   (should overlap)")
        # yaw too (degrees, relative to start): did the rover TURN while est moved and truth didn't?
        ey = np.interp(tu, times, np.unwrap(states[:, 2]))
        ty = None if truth_yaw is None else np.interp(tu, truth_yaw[0], np.unwrap(truth_yaw[1]))
        print("   t(s)    est x,y          truth x,y        est yaw  truth yaw (deg)")
        for n in range(0, len(tu), 10):
            tyd = "   n/a" if ty is None else f"{np.degrees(ty[n]-ty[0]):7.1f}"
            print(f"  {tu[n]-tu[0]:6.1f}   {est_u[n,0]-est_u[0,0]:7.2f},{est_u[n,1]-est_u[0,1]:7.2f}   "
                  f"{tru_u[n,0]-tru_u[0,0]:7.2f},{tru_u[n,1]-tru_u[0,1]:7.2f}   "
                  f"{np.degrees(ey[n]-ey[0]):7.1f}  {tyd}")
        print(f"error at the END: {err[-1]:.3f} m,  worst error: {err.max():.3f} m "
              f"at {times[int(err.argmax())] - times[0]:.1f} s into the run")
        if local is not None:
            print("RMSE of ekf_local vs ground truth: "
                  f"{rmse(interp_xy(tt, lt, lxy), txy):.3f} m")
        if raw is not None:
            # the baseline: raw wheel odometry with no filtering at all
            rt, rxy = raw
            print("RMSE of RAW wheel odom vs ground truth: "
                  f"{rmse(interp_xy(tt, rt, rxy), txy):.3f} m")

# rosbag2 reading (container only)
def stamp_sec(header):
    # header.stamp as seconds, or None if it's empty (some messages don't set it)
    s = header.stamp
    return s.sec + s.nanosec * 1e-9 if (s.sec or s.nanosec) else None


def pose_of(msg):
    # works for Odometry (msg.pose.pose) and PoseStamped (msg.pose)
    p = msg.pose.pose if hasattr(msg.pose, 'pose') else msg.pose
    q = p.orientation
    return p.position.x, p.position.y, yaw_from_quat((q.x, q.y, q.z, q.w))


def choose_marker(markers, pick=None):
    # the ground truth topic is a MarkerArray with one mesh per part of the robot
    # (chassis, wheels...). what we want is the robot's main body, so:
    #   1) if we passed a marker id on the command line, use exactly that one
    #   2) else prefer a mesh whose file name says base/chassis/body
    #   3) else fall back to the first marker (and the script prints a warning)
    if pick is not None:
        for m in markers:
            if m.id == pick:
                return m
    for m in markers:
        mesh = getattr(m, 'mesh_resource', '').lower()
        if any(w in mesh for w in ('base', 'chassis', 'body')):
            return m
    for m in markers:
        if any(w in m.ns.lower() for w in ('robot', 'ghost')):
            return m
    return markers[0]


def truth_pose(msg, pick=None):
    """(stamp or None, x, y, yaw) from a ground truth message, or None if it's empty.
    handles MarkerArray (what gazebo_world/ground_truth is) and Odometry/PoseStamped"""
    if hasattr(msg, 'markers'):
        if not msg.markers:
            return None
        m = choose_marker(msg.markers, pick)
        q = m.pose.orientation
        return (stamp_sec(m.header), m.pose.position.x, m.pose.position.y,
                yaw_from_quat((q.x, q.y, q.z, q.w)))
    x, y, yaw = pose_of(msg)
    return stamp_sec(msg.header), x, y, yaw


def to_sim_time(stamp, tns, clock_t, clock_sim):
    """a message's time in SIM time. use its header stamp if it has one. if not,
    the bag's receive time is wall-clock (~1.7e9) which doesn't match sim time,
    so convert it using the /clock messages recorded in the same bag"""
    if stamp is not None:
        return stamp
    if len(clock_t) == 0:
        return tns * 1e-9
    return float(np.interp(tns * 1e-9, clock_t, clock_sim))


def read_bag(path, pick=None):
    # open the bag, keep the topics we care about, turn them into events
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = ('/wheel_odom', '/imu/data', '/odometry/local',
              '/gazebo_world/ground_truth', '/clock')
    raw_events, raw_local, raw_truth = [], [], []
    clock_t, clock_sim = [], []
    shown = False
    while reader.has_next():
        topic, raw, tns = reader.read_next()
        if topic not in wanted:
            continue
        msg = deserialize_message(raw, get_message(types[topic]))
        if topic == '/clock':
            clock_t.append(tns * 1e-9)
            clock_sim.append(msg.clock.sec + msg.clock.nanosec * 1e-9)
        elif topic == '/wheel_odom':
            x, y, yaw = pose_of(msg)
            raw_events.append((stamp_sec(msg.header), tns, 'wheel',
                               (x, y, yaw, msg.twist.twist.linear.x)))
        elif topic == '/imu/data':
            raw_events.append((stamp_sec(msg.header), tns, 'imu', (msg.angular_velocity.z,)))
        elif topic == '/odometry/local':
            x, y, _ = pose_of(msg)
            raw_local.append((stamp_sec(msg.header), tns, x, y))
        else:
            if not shown and hasattr(msg, 'markers') and msg.markers:
                shown = True
                print('ground truth markers (first message):')
                for m in msg.markers:
                    mesh = getattr(m, 'mesh_resource', '')[-45:]
                    print(f'   id={m.id:<3} mesh=...{mesh}  x={m.pose.position.x:.3f} y={m.pose.position.y:.3f}')
                chosen = choose_marker(msg.markers, pick)
                print(f'   using marker id={chosen.id}  (pick another: python3 replay_bag.py <bag> <id>)')
            tp = truth_pose(msg, pick)
            if tp is not None:
                raw_truth.append((tp[0], tns, tp[1], tp[2], tp[3]))
    # now that all /clock messages are known, fix up any missing stamps
    events = [(to_sim_time(st, tn, clock_t, clock_sim), k, d) for st, tn, k, d in raw_events]
    local = [(to_sim_time(st, tn, clock_t, clock_sim), x, y) for st, tn, x, y in raw_local]
    truth = [(to_sim_time(st, tn, clock_t, clock_sim), x, y, yaw) for st, tn, x, y, yaw in raw_truth]
    events.sort(key=lambda e: e[0])
    return events, np.array(local), np.array(truth), types


def trim_to_truth(events, local, truth):
    """the sim's ground truth topic has two bad habits: (1) the first sample can be a stale
    pose, so truth jumps many meters in the first second, and (2) it can freeze and keep
    publishing the last pose forever. comparing against either makes the filter look awful.
    so keep only the stretch AFTER the big jump and BEFORE the freeze.
    returns (events, local, truth, tstart, tlast, notes); tlast None = truth never moves"""
    notes = []
    if len(truth) < 2:
        return events, local, truth, None, None, notes
    step = np.linalg.norm(np.diff(truth[:, 1:3], axis=0), axis=1)
    big = np.where(step > 2.0)[0]            # a rover can't move 2 m between two samples
    tstart = float(truth[0, 0])
    if len(big):
        tstart = float(truth[big[-1] + 1, 0])
        notes.append(f'ground truth JUMPS {step[big[-1]]:.1f} m at sim t={tstart:.1f} s '
                     '(stale first sample or a teleport), so only scoring after that')
    moved = np.where(step > 1e-4)[0]
    moved = moved[truth[moved + 1, 0] >= tstart]
    if len(moved) == 0:
        return events, local, truth, tstart, None, notes
    tlast = float(truth[moved[-1] + 1, 0])
    if tlast < truth[-1, 0] - 2.0:
        notes.append(f'ground truth FREEZES at sim t={tlast:.1f} s, so only scoring up to there')
    tend = tlast + 1.0
    keep = [e for e in events if tstart <= e[0] <= tend]
    loc = local[(local[:, 0] >= tstart) & (local[:, 0] <= tend)] if len(local) else local
    tru = truth[(truth[:, 0] >= tstart) & (truth[:, 0] <= tend)]
    return keep, loc, tru, tstart, tlast, notes


def align_truth(truth, x0, y0, yaw0):
    """gazebo's truth is in the world frame but the filter works in the odom frame,
    which starts at the rover's first pose. this rotates/shifts the truth so both
    start at the same place"""
    tx0, ty0, th0 = truth[0, 1:4]
    # rotate so truth's starting heading matches the filter's starting heading (yaw0).
    # (if the window starts mid-run the odom heading isn't 0, so -th0 alone is wrong)
    c, s = np.cos(yaw0 - th0), np.sin(yaw0 - th0)
    d = truth[:, 1:3] - [tx0, ty0]
    xy = np.c_[c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1]]
    return truth[:, 0], xy + [x0, y0]


if __name__ == '__main__':
    # read the bag, run the filter, line up truth, print the report, save a csv
    pick = int(sys.argv[2]) if len(sys.argv) > 2 else None   # optional: which ground truth marker id
    events, local, truth, types = read_bag(sys.argv[1], pick)
    print('topic types in bag:', types.get('/gazebo_world/ground_truth'))
    if len(truth):
        events, local, truth, tstart, tlast, notes = trim_to_truth(events, local, truth)
        for n in notes:
            print('WARNING:', n)
        if tlast is None:
            print('WARNING: ground truth never moves in the usable part of this bag, so no accuracy numbers')
            truth = truth[:0]
        else:
            print(f'scoring window: sim t={tstart:.1f} to {tlast:.1f} s ({tlast - tstart:.1f} s)')
    times, states, nis = run_filter(events)
    loc = (local[:, 0], local[:, 1:3]) if len(local) else None
    tru = None
    if len(truth):
        w0 = next(d for t, k, d in events if k == 'wheel')
        tru = align_truth(truth, w0[0], w0[1], w0[2])
    wheel = [(t, d) for t, k, d in events if k == 'wheel']
    raw = (np.array([t for t, d in wheel]), np.array([[d[0], d[1]] for t, d in wheel]))
    tyaw = (truth[:, 0], truth[:, 3] - truth[0, 3]) if len(truth) else None
    report(times, states, nis, loc, tru, raw, tyaw)
    np.savetxt('replay_output.csv', np.c_[times, states],
               delimiter=',', header='t,x,y,yaw,v,w', comments='')
    print('wrote replay_output.csv')
