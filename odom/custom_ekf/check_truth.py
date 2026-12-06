"""is /gazebo_world/ground_truth actually changing in this bag?
usage: python3 check_truth.py <bag>
for every marker: how many messages, how many DIFFERENT poses, and where it started/ended"""
import sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag = sys.argv[1]
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
            rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
T = '/gazebo_world/ground_truth'
rec = {}          # marker id maps to a list of (receive time s, x, y)
nmsg = 0
t_first = None
while reader.has_next():
    topic, raw, tns = reader.read_next()
    if topic != T:
        continue
    msg = deserialize_message(raw, get_message(types[T]))
    nmsg += 1
    t = tns * 1e-9
    t_first = t if t_first is None else t_first
    for m in msg.markers:
        rec.setdefault(m.id, []).append((t - t_first, m.pose.position.x, m.pose.position.y))

print(f"{nmsg} messages on {T}")
for mid, rows in sorted(rec.items()):
    poses = {(round(x, 4), round(y, 4)) for _, x, y in rows}
    # last time the pose changed
    last_change = 0.0
    for a, b in zip(rows, rows[1:]):
        if abs(a[1] - b[1]) > 1e-4 or abs(a[2] - b[2]) > 1e-4:
            last_change = b[0]
    # biggest jump between two consecutive samples = a teleport/respawn if it's large
    jump, jt = 0.0, 0.0
    for a, b in zip(rows, rows[1:]):
        d = ((a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2) ** 0.5
        if d > jump:
            jump, jt = d, b[0]
    x0, y0 = rows[0][1:]
    x1, y1 = rows[-1][1:]
    print(f"marker {mid}: {len(rows)} samples, {len(poses)} distinct poses, "
          f"start ({x0:.2f},{y0:.2f}) end ({x1:.2f},{y1:.2f}), "
          f"last change at {last_change:.1f} s of {rows[-1][0]:.1f} s, "
          f"biggest single jump {jump:.2f} m at {jt:.1f} s")
