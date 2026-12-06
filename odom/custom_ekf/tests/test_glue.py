"""tests for ros_glue.py (the ROS-free part of the node)"""
import numpy as np
from ros_glue import FilterRunner, ros_covariances, yaw_from_quat, quat_from_yaw
from replay_bag import run_filter, Q, P0, R_WHEEL_POSE, R_WHEEL_V, R_GYRO
from test_replay import synth


def test_quaternion_round_trip():
    # yaw to quaternion and back to yaw should give the same yaw
    for yaw in (-3.0, -0.5, 0.0, 1.2, 3.0):
        assert np.isclose(yaw_from_quat(*quat_from_yaw(yaw)), yaw)


def test_covariance_layout():
    # our P (x, y, theta, v, omega) must land in the right ROS slots
    P = np.diag([1.0, 2.0, 3.0, 4.0, 5.0])
    pose, twist = ros_covariances(P)
    pose, twist = np.array(pose).reshape(6, 6), np.array(twist).reshape(6, 6)
    assert pose[0, 0] == 1.0 and pose[1, 1] == 2.0 and pose[5, 5] == 3.0   # x, y, yaw
    assert twist[0, 0] == 4.0 and twist[5, 5] == 5.0                        # v, omega
    assert pose[2, 2] >= 1e5 and twist[1, 1] >= 1e5                        # unknown = huge
    assert len(pose.flatten()) == 36


def test_runner_matches_replay_filter():
    # the live node logic must give the SAME answer as the replay script on the
    # same data, otherwise the node and our replay results disagree
    ev, _ = synth()
    times, states, _ = run_filter(ev)
    r = FilterRunner(Q, P0, R_WHEEL_POSE, R_WHEEL_V, R_GYRO)
    out = []
    for t, kind, d in ev:
        if r.handle(t, kind, d) and r.ekf is not None and t > ev[0][0]:
            out.append(r.x)
    assert np.allclose(np.array(out)[-1], states[-1])


def test_runner_drops_late_message():
    r = FilterRunner(Q, P0, R_WHEEL_POSE, R_WHEEL_V, R_GYRO)
    r.handle(10.0, 'wheel', (0, 0, 0, 0.5))
    r.handle(10.1, 'imu', (0.0,))
    assert r.handle(10.05, 'imu', (0.0,)) is False    # older than the filter
    assert r.dropped == 1


def test_runner_ignores_imu_before_first_wheel():
    # the filter starts at the first wheel pose, so an imu message first does nothing
    r = FilterRunner(Q, P0, R_WHEEL_POSE, R_WHEEL_V, R_GYRO)
    assert r.handle(1.0, 'imu', (0.1,)) is False and r.ekf is None
