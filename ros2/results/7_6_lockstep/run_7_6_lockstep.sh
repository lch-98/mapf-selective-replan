#!/bin/bash
# 7-6 본 실험을 lockstep(34.6.7-1, LiDAR 스캔 빠짐 막기)으로 다시: 옵션은 results/7_6/run_7_6.sh와 같고 --lockstep만 더함.
cd /home/lee/mapf-selective-replan/ros2
# AI 셸에는 ~/.bashrc의 CYCLONEDDS_URI가 안 들어오므로 직접 넣는다(ros2/README.md "로봇이 안 뜰 때")
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo" multicast="true"/></Interfaces></General></Domain></CycloneDDS>'
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 daemon stop >/dev/null 2>&1
R=results/7_6_lockstep
mkdir -p $R
F="--pass-through --robust-estop --detection lidar --record --lockstep"
C="corridor10_r6_s2_ob1 corridor10_r6_s3_ob1 corridor10_r6_s4_ob1 corridor10_r6_s13_ob1 corridor10_r6_s17_ob1"
O="open10_r6_s9_ob1 open10_r6_s19_ob1 open10_r6_s28_ob1 open10_r6_s32_ob1 open10_r6_s20_ob1"
jobs() { for s in "$@"; do echo "$s:ours $s:full"; done; }
ros2 run mapf_gazebo run_batch --out-root $R/base $F $(jobs $C $O) > $R/base.log 2>&1
ros2 run mapf_gazebo run_batch --out-root $R/twait0 $F --extra="--t-wait 0" $(jobs $C) > $R/twait0.log 2>&1
ros2 run mapf_gazebo run_batch --out-root $R/twait10 $F --extra="--t-wait 10" $(jobs $C) > $R/twait10.log 2>&1
ros2 run mapf_gazebo run_batch --out-root $R/d1 $F --extra="--d-detect 1.0" $(jobs $C) > $R/d1.log 2>&1
ros2 run mapf_gazebo run_batch --out-root $R/d3 $F --extra="--d-detect 3.0" $(jobs $C) > $R/d3.log 2>&1
N="corridor10_r6_s2 corridor10_r6_s3 corridor10_r6_s4 corridor10_r6_s13 corridor10_r6_s17 open10_r6_s9 open10_r6_s19 open10_r6_s28 open10_r6_s32 open10_r6_s20"
ros2 run mapf_gazebo run_batch --out-root $R/noobs $F $(for s in $N; do echo "$s:ours"; done) > $R/noobs.log 2>&1
echo "7-6 lockstep 끝"
