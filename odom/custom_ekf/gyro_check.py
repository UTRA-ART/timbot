"""does the gyro agree with the wheels, or with ground truth?
usage (inside the container): python3 gyro_check.py loop3
prints how far the robot has turned (degrees) according to: the integrated gyro,
the wheel odometry, and ground truth, at 5 s steps over the valid-truth window"""
import sys
import numpy as np
import replay_bag as rb

events, local, truth, types = rb.read_bag(sys.argv[1])
events, local, truth, tstart, tlast, notes = rb.trim_to_truth(events, local, truth)
for n in notes:
    print('WARNING:', n)
imu = np.array([(t, d[0]) for t, k, d in events if k == 'imu'])
wh = np.array([(t, d[2]) for t, k, d in events if k == 'wheel'])
print(f'{len(imu)} imu samples, {len(wh)} wheel samples in the window')
# integrate the gyro (trapezoid), starting at zero
gyro_yaw = np.r_[0, np.cumsum(0.5 * (imu[1:, 1] + imu[:-1, 1]) * np.diff(imu[:, 0]))]
wheel_yaw = np.unwrap(wh[:, 1]) - np.unwrap(wh[:, 1])[0]
truth_yaw = np.unwrap(truth[:, 3]) - np.unwrap(truth[:, 3])[0]
print('mean gyro z: %.3f rad/s' % imu[:, 1].mean())
print('  t(s)   gyro      wheels    truth   (degrees turned since start)')
for dt in np.arange(5, tlast - tstart + 0.1, 5):
    t = tstart + dt
    g = np.degrees(np.interp(t, imu[:, 0], gyro_yaw))
    w = np.degrees(np.interp(t, wh[:, 0], wheel_yaw))
    r = np.degrees(np.interp(t, truth[:, 0], truth_yaw))
    print(f'{dt:6.1f} {g:8.1f} {w:9.1f} {r:8.1f}')
