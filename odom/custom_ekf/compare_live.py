"""compares the LIVE node (/odometry/local_py) against robot_localization (/odometry/local) in a bag
usage: python3 compare_live.py <bag>
record the bag with both topics, e.g.
  ros2 bag record -o live1 /wheel_odom /imu/data /odometry/local /odometry/local_py /clock"""
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw_of(q):
    # only the yaw angle is needed
    return np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    out = {'/odometry/local': [], '/odometry/local_py': []}
    clk_w, clk_s = [], []
    while reader.has_next():
        topic, raw, tns = reader.read_next()
        if topic == '/clock':
            m = deserialize_message(raw, get_message(types[topic]))
            clk_w.append(tns * 1e-9)
            clk_s.append(m.clock.sec + m.clock.nanosec * 1e-9)
        elif topic in out:
            m = deserialize_message(raw, get_message(types[topic]))
            p = m.pose.pose
            out[topic].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                               p.position.x, p.position.y, yaw_of(p.orientation)))
    return {k: np.array(v) for k, v in out.items()}


d = read(sys.argv[1])
a, b = d['/odometry/local'], d['/odometry/local_py']
print(f"/odometry/local: {len(a)} msgs   /odometry/local_py: {len(b)} msgs")
if len(a) < 2 or len(b) < 2:
    sys.exit('need both topics in the bag (record /odometry/local and /odometry/local_py)')
for name, arr in (('local', a), ('local_py', b)):
    dur = arr[-1, 0] - arr[0, 0]
    print(f"  {name}: {len(arr) / max(dur, 1e-9):.1f} Hz of sim time over {dur:.1f} s")
t0 = max(a[0, 0], b[0, 0])
t1 = min(a[-1, 0], b[-1, 0])
t = np.arange(t0, t1, 0.05)
ax, ay = np.interp(t, a[:, 0], a[:, 1]), np.interp(t, a[:, 0], a[:, 2])
bx, by = np.interp(t, b[:, 0], b[:, 1]), np.interp(t, b[:, 0], b[:, 2])
ayw = np.interp(t, a[:, 0], np.unwrap(a[:, 3]))
byw = np.interp(t, b[:, 0], np.unwrap(b[:, 3]))
# both filters start from slightly different times, so remove the starting offset
dx, dy = (bx - ax) - (bx[0] - ax[0]), (by - ay) - (by[0] - ay[0])
dyaw = np.degrees((byw - ayw) - (byw[0] - ayw[0]))
err = np.hypot(dx, dy)
print(f"position difference over {t1 - t0:.1f} s: RMSE {np.sqrt(np.mean(err ** 2)):.3f} m, max {err.max():.3f} m")
print(f"yaw difference: RMSE {np.sqrt(np.mean(dyaw ** 2)):.2f} deg, max {np.abs(dyaw).max():.2f} deg")
print(f"path length  local: {np.sum(np.hypot(np.diff(ax), np.diff(ay))):.2f} m   local_py: {np.sum(np.hypot(np.diff(bx), np.diff(by))):.2f} m")
print("small differences means the node matches ekf_local, large and growing means something is off")
