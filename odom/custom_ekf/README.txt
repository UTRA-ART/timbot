our ekf folder

what goes where
  the .py files in this folder are the code. they import each other like
  "from ekf import ...", so they all have to stay in the SAME folder
  (that's also why we copy them flat into ~/timbot/bags for the sim)
  tests/ has the unit tests, they run on a laptop with no ros
  docs/ has our notes

on a laptop (no ros needed)
  cd ekf
  python3 -m pytest -q          # should say 33 passed

in the sim container (source ros first, files copied into /ws/src/timbot/bags)
  python3 ekf_local_node.py --ros-args -p use_sim_time:=true     # local ekf, publishes /odometry/local_py
  python3 ekf_global_node.py --ros-args -p use_sim_time:=true    # global ekf, publishes /odometry/global_py
  python3 compare_live.py live2          # live node vs ekf_local
  python3 replay_bag.py loop3            # replay a bag, score vs ground truth
  python3 tune_replay.py loop3           # try lots of noise settings
  python3 gyro_check.py loop3            # gyro vs wheels vs truth yaw
  python3 check_truth.py loop3           # is the ground truth topic moving

copy to the sim folder from the laptop (only the .py files, not tests or docs)
  cp ~/PycharmProjects/ekf/*.py ~/timbot/bags/

files
  ekf.py              local filter
  ekf_global.py       global filter core (gating, map to odom)
  ros_glue.py         message conversion and the local FilterRunner
  global_glue.py      gps to map conversion and the global runner
  ekf_local_node.py   ros node for the local filter
  ekf_global_node.py  ros node for the global filter
  replay_bag.py       replay a bag through the filter and score it
  tune_replay.py      try lots of noise settings
  compare_live.py     live node vs ekf_local from a bag
  gyro_check.py       gyro vs wheels vs truth yaw
  check_truth.py      checks if the sim ground truth is moving
