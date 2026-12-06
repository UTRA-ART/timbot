"""replay a bag through our global ekf (odom and gps) and see how it does

same idea as replay_bag.py but for the global filter. the bag needs /odometry/local,
/gps/fix_cov (or /gps/fix, then pass --gps-topic /gps/fix) and /clock

two other topics help but aren't needed. /tf_static has the utm to map transform
(the datum), and if it's not in the bag you pass --datum-lat --datum-lon --heading-deg.
/odometry/global_py is what the live node published, so we can check the replay matches it

run this inside the sim container (needs rclpy and rosbag2_py):
    source /opt/ros/humble/setup.bash
    python3 replay_global.py /ws/src/timbot/bags/gps1
    python3 replay_global.py gps1 --plot        (saves gps1_global.png, needs matplotlib)

needs ekf.py, ekf_global.py, global_glue.py and replay_bag.py in the same folder

the sim has no real ground truth for the map frame, so what it checks is how close
the filter stays to the gps fixes, how much smoother it is than raw gps, how many fixes
got gated out, whether the replay matches the live node, and how big the map to odom
jumps are (nav2 sees those)
"""
import sys
import argparse
import numpy as np

from ekf import IX, IY
from global_glue import GlobalRunner, latlon_to_map, pick_zone, std_from_cov
from replay_bag import stamp_sec, pose_of, to_sim_time, interp_xy, rmse
from ros_glue import yaw_from_quat

# noise settings, same placeholders as the live node. tune them on a real bag
Q = np.diag([1e-3, 1e-3, 1e-4, 1e-1, 1e-1])


def run_global(events, init_pos_std=5.0, P0_yaw=0.5, R_v=0.05, R_w=0.05, Q=Q):
    """run the global filter over a list of events sorted by time

    events: (t, kind, data)
        kind 'odom': data = (x, y, yaw, v, w)   from /odometry/local
        kind 'gps':  data = (x_map, y_map, std)
    returns a dict of arrays:
        t, state (n, 5), map_T_odom (n, 3)   one row per odom message
        gps_t, gps_xy, gps_used (bool)       one row per gps fix
        odom_xy                              the local odom position at each row of t
        dropped                              how many late messages got thrown away
    """
    run = GlobalRunner(Q, P0_yaw=P0_yaw, R_v=R_v, R_w=R_w, init_pos_std=init_pos_std)
    t_out, st, mo, odom_xy = [], [], [], []
    gps_t, gps_xy, gps_used = [], [], []
    for t, kind, d in events:
        if kind == 'odom':
            if run.handle_odom(t, *d):
                t_out.append(t)
                st.append(run.g.f.x.copy())
                mo.append(run.map_T_odom)
                odom_xy.append(d[:2])
        else:
            used = run.handle_gps(t, d[0], d[1], d[2])
            gps_t.append(t); gps_xy.append(d[:2]); gps_used.append(bool(used))
    return dict(t=np.array(t_out), state=np.array(st), map_T_odom=np.array(mo),
                odom_xy=np.array(odom_xy), gps_t=np.array(gps_t),
                gps_xy=np.array(gps_xy), gps_used=np.array(gps_used, dtype=bool),
                dropped=run.dropped)


def jitter(xy):
    # how much a path wobbles: rms of the change in step size from one point to the next
    # (a straight smooth path gives about 0, a noisy one gives a lot)
    step = np.diff(xy, axis=0)
    return float(np.sqrt(np.mean(np.sum(np.diff(step, axis=0) ** 2, axis=1))))


def report(res, live=None):
    t, st = res['t'], res['state']
    if len(t) < 2:
        print('not enough odom messages to say anything')
        return
    xy = st[:, [IX, IY]]
    print(f"\nrun is {t[-1] - t[0]:.1f} s of sim time, {len(t)} filter outputs")
    print(f"late messages dropped: {res['dropped']}")

    n_gps, n_used = len(res['gps_t']), int(res['gps_used'].sum())
    print(f"gps fixes: {n_used} used, {n_gps - n_used} gated out, {n_gps} total")
    if n_gps < 2:
        print('no gps in the window, nothing more to check')
        return

    # one garbage fix can be thousands of km off and wreck every number below, so the
    # numbers only use the fixes the filter kept. the ones it threw out get listed here
    used = res['gps_used']
    out_xy, out_t = res['gps_xy'][~used], res['gps_t'][~used]
    for k in range(min(len(out_t), 5)):
        d = float(np.hypot(*(out_xy[k] - interp_xy([out_t[k]], t, xy)[0])))
        print(f"   gated fix at t={out_t[k] - t[0]:.1f} s: map x={out_xy[k][0]:.1f} y={out_xy[k][1]:.1f}, "
              f"{d:.1f} m from the filter")
    if used.sum() < 2:
        print('almost every fix was gated out, nothing more to check')
        return
    g_xy, g_t = res['gps_xy'][used], res['gps_t'][used]
    f_at_g = interp_xy(g_t, t, xy)
    o_at_g = interp_xy(g_t, t, res['odom_xy'])
    print("\nrms distance to the gps fixes (m):")
    print(f"   our global filter   {rmse(f_at_g, g_xy):.2f}")
    print(f"   local odom alone    {rmse(o_at_g, g_xy):.2f}   (this is what drift looks like)")
    print("   the gps itself is off by a few m (about 7 if the std is 5), so the filter should")
    print("   land near that, not near zero. what matters is it stays there while odom alone")
    print("   keeps growing. if odom is already close to gps then gps isn't doing much here")

    # second half only, after the filter has had time to settle
    half = len(g_t) // 2
    print(f"   second half only:   filter {rmse(f_at_g[half:], g_xy[half:]):.2f}, "
          f"odom {rmse(o_at_g[half:], g_xy[half:]):.2f}")

    print(f"\njitter (m, lower is smoother): filter {jitter(xy):.4f}, "
          f"raw gps {jitter(g_xy):.4f}, local odom {jitter(res['odom_xy']):.4f}")

    mo = res['map_T_odom']
    jump = np.hypot(*np.diff(mo[:, :2], axis=0).T)
    print(f"\nmap to odom at the end: x={mo[-1, 0]:.2f} y={mo[-1, 1]:.2f} "
          f"yaw={np.degrees(mo[-1, 2]):.1f} deg")
    print(f"biggest single jump in map to odom: {jump.max():.3f} m "
          f"(typical {np.median(jump):.4f} m)")
    print("   one big jump near the start is fine, the first fixes pull it off its starting")
    print("   guess. big jumps later would be bad for nav2")

    if live is not None and len(live) > 1:
        lt, lxy = live[:, 0], live[:, 1:3]
        # only compare where the live node was running
        m = (t >= lt[0]) & (t <= lt[-1])
        if m.sum() > 1:
            d = rmse(xy[m], interp_xy(t[m], lt, lxy))
            print(f"\nreplay vs the live node's /odometry/global_py: {d:.3f} m rms")
            print("   should be small. if it's not then the live node and this script aren't")
            print("   doing the same thing (noise settings or datum are different)")


def read_bag(path, gps_topic='/gps/fix_cov', datum=None, zone=None):
    """open the bag and turn it into events. datum is (e0, n0, yaw_enu) or None,
    in which case we look for utm to map in /tf_static"""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = ('/odometry/local', gps_topic, '/odometry/global_py', '/tf_static', '/clock')
    raw_odom, raw_gps, raw_live = [], [], []
    clock_t, clock_sim = [], []
    while reader.has_next():
        topic, raw, tns = reader.read_next()
        if topic not in wanted:
            continue
        msg = deserialize_message(raw, get_message(types[topic]))
        if topic == '/clock':
            clock_t.append(tns * 1e-9)
            clock_sim.append(msg.clock.sec + msg.clock.nanosec * 1e-9)
        elif topic == '/tf_static':
            for tf in msg.transforms:
                if tf.header.frame_id == 'utm' and tf.child_frame_id == 'map' and datum is None:
                    q = tf.transform.rotation
                    datum = (tf.transform.translation.x, tf.transform.translation.y,
                             yaw_from_quat(q.x, q.y, q.z, q.w))
                    print(f"datum from /tf_static: E={datum[0]:.2f} N={datum[1]:.2f} "
                          f"yaw={np.degrees(datum[2]):.1f} deg")
        elif topic == '/odometry/local':
            x, y, yaw = pose_of(msg)
            raw_odom.append((stamp_sec(msg.header), tns, (x, y, yaw, msg.twist.twist.linear.x,
                                                          msg.twist.twist.angular.z)))
        elif topic == '/odometry/global_py':
            x, y, _ = pose_of(msg)
            raw_live.append((stamp_sec(msg.header), tns, x, y))
        else:
            if msg.status.status < 0:       # no fix
                continue
            raw_gps.append((stamp_sec(msg.header), tns,
                            (msg.latitude, msg.longitude, std_from_cov(msg.position_covariance))))
    if datum is None:
        sys.exit("no utm to map in /tf_static and no --datum-lat/--datum-lon given, can't place the gps")
    if not raw_gps:
        sys.exit(f"no fixes on {gps_topic} in the bag (is it recorded? try --gps-topic /gps/fix)")

    events = [(to_sim_time(s, tn, clock_t, clock_sim), 'odom', d) for s, tn, d in raw_odom]
    if zone is None:
        zone = pick_zone(raw_gps[0][2][0], raw_gps[0][2][1], *datum)
        print(f"using utm zone {zone}")
    for s, tn, (lat, lon, std) in raw_gps:
        x, y = latlon_to_map(lat, lon, datum[0], datum[1], datum[2], zone)
        events.append((to_sim_time(s, tn, clock_t, clock_sim), 'gps', (x, y, std)))
    events.sort(key=lambda e: e[0])
    live = np.array([(to_sim_time(s, tn, clock_t, clock_sim), x, y)
                     for s, tn, x, y in raw_live]) if raw_live else None
    return events, live


def make_plot(res, bag):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('no matplotlib here, skipping the plot')
        return
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.plot(res['odom_xy'][:, 0], res['odom_xy'][:, 1], color='gray', lw=1, label='local odom alone')
    g = res['gps_xy'][res['gps_used']]      # the gated fixes can be millions of m away and squash the plot
    ax.plot(g[:, 0], g[:, 1], '.', color='tab:red', ms=3, alpha=0.5, label='gps fixes')
    ax.plot(res['state'][:, IX], res['state'][:, IY], color='tab:blue', lw=2, label='our global filter')
    ax.set_aspect('equal'); ax.set_xlabel('map x (m)'); ax.set_ylabel('map y (m)')
    ax.legend(); ax.grid(alpha=0.3)
    out = bag.rstrip('/').split('/')[-1] + '_global.png'
    fig.savefig(out, dpi=120, bbox_inches='tight')
    print(f"saved {out}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--gps-topic', default='/gps/fix_cov')
    ap.add_argument('--datum-lat', type=float)
    ap.add_argument('--datum-lon', type=float)
    ap.add_argument('--heading-deg', type=float, default=0.0)
    ap.add_argument('--init-pos-std', type=float, default=5.0)
    ap.add_argument('--plot', action='store_true')
    a = ap.parse_args()

    datum, zone = None, None
    if a.datum_lat is not None and a.datum_lon is not None:
        import utm
        e0, n0, zone, _ = utm.from_latlon(a.datum_lat, a.datum_lon)
        datum = (e0, n0, np.radians(a.heading_deg))
    events, live = read_bag(a.bag, a.gps_topic, datum, zone)
    res = run_global(events, init_pos_std=a.init_pos_std)
    report(res, live)
    if a.plot:
        make_plot(res, a.bag)


if __name__ == '__main__':
    main()