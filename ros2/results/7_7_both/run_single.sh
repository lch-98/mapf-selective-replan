#!/bin/bash
# 34.7.11: 장애물 1개인 7-6 장면을 두 스위치를 모두 켜고 다시 — 7_6_lockstep/base와 비교. ros2/에서 실행.
source /opt/ros/humble/setup.bash; source install/setup.bash
O="--pass-through --robust-estop --detection lidar --lockstep --skip-unaffected --batch-obstacles"
ros2 run mapf_gazebo run_batch --out-root results/7_7_both/single $O corridor10_r6_s2_ob1:ours corridor10_r6_s13_ob1:ours corridor10_r6_s4_ob1:full open10_r6_s28_ob1:ours open10_r6_s9_ob1:full
