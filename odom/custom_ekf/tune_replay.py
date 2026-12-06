"""try lots of noise settings on one bag and rank them against ground truth
usage (inside the container):  python3 tune_replay.py loop3

only the part of the bag where truth is valid gets scored (replay_bag.trim_to_truth),
so the score is based on a SHORT window. don't over-trust small differences!
"""
import sys
import itertools
import numpy as np
import replay_bag as rb


def wrap(a):
    # wrap angles to (-pi, pi]
    return (a + np.pi) % (2 * np.pi) - np.pi


def evaluate(events, truth, pos_std, yaw_std, gyro_std, q_omega):
    """run the filter with these settings, return (pos rmse m, yaw rmse deg, mean nis)"""
    rb.R_WHEEL_POSE = np.diag([pos_std ** 2, pos_std ** 2, yaw_std ** 2])
    rb.R_GYRO = gyro_std ** 2
    rb.Q = np.diag([1e-3, 1e-3, 1e-3, 1e-1, q_omega])
    times, states, nis = rb.run_filter(events)
    w0 = next(d for t, k, d in events if k == 'wheel')
    tt, txy = rb.align_truth(truth, w0[0], w0[1], w0[2])
    pos = rb.rmse(states[:, :2], rb.interp_xy(times, tt, txy))
    # truth heading in the filter's frame = start heading + how far truth has turned
    tyaw = w0[2] + np.interp(times, truth[:, 0], np.unwrap(truth[:, 3] - truth[0, 3]))
    yerr = np.degrees(wrap(states[:, 2] - tyaw))
    return pos, float(np.sqrt(np.mean(yerr ** 2))), float(nis.mean())


if __name__ == '__main__':
    events, local, truth, types = rb.read_bag(sys.argv[1])
    events, local, truth, tstart, tlast, notes = rb.trim_to_truth(events, local, truth)
    for n in notes:
        print('WARNING:', n)
    print(f'scoring window: {tlast - tstart:.1f} s of sim time\n')
    base = (0.05, 0.05, 0.02, 1e-1)        # the current placeholder settings
    grid = list(itertools.product([0.02, 0.05], [0.02, 0.05, 0.1, 0.3],
                                  [0.002, 0.005, 0.01, 0.02, 0.05], [1e-2, 1e-1, 1.0]))
    rows = []
    for g in grid:
        rows.append((g, *evaluate(events, truth, *g)))
    rows.sort(key=lambda r: r[1])           # best position error first
    b = next(r for r in rows if r[0] == base)
    print(f'current settings {base}:  pos RMSE {b[1]:.3f} m, yaw RMSE {b[2]:.1f} deg, NIS {b[3]:.2f}\n')
    print('best 8 by position error:')
    print('  pos_std yaw_std gyro_std q_omega |  pos RMSE   yaw RMSE   NIS')
    for g, p, y, n in rows[:8]:
        print(f'  {g[0]:7.3f} {g[1]:7.3f} {g[2]:8.3f} {g[3]:7.2f} |  {p:7.3f} m  {y:7.1f} deg  {n:5.2f}')
    print('\nbest 5 by yaw error:')
    for g, p, y, n in sorted(rows, key=lambda r: r[2])[:5]:
        print(f'  {g[0]:7.3f} {g[1]:7.3f} {g[2]:8.3f} {g[3]:7.2f} |  {p:7.3f} m  {y:7.1f} deg  {n:5.2f}')
