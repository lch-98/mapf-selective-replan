#!/bin/bash
# 34.7.11: --skip-unaffected와 --batch-obstacles를 함께 켠 확인(두 장면 × 두 방법). ros2/에서 실행.
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mapf_exec mapf_ros mapf_gazebo > results/7_7_both/colcon.log 2>&1 || { tail results/7_7_both/colcon.log; exit 1; }
source install/setup.bash
O="--pass-through --robust-estop --detection lidar --lockstep --skip-unaffected --batch-obstacles"
ros2 run mapf_gazebo run_batch --out-root results/7_7_both $O corridor10_r6_s2_ob3:ours corridor10_r6_s2_ob3:full corridor10_r6_s2_free_ob2:ours corridor10_r6_s2_free_ob2:full
