#!/bin/bash
# 35장: 길을 막는 장애물 수(1·3·5·10개)를 늘리는 큰 맵 실험. 저장소 최상위에서 실행.
#   time_*.csv    : 스레드 1개 — 계산 시간용(다른 작업이 없을 때 돌릴 것)
#   quality_*.csv : 스레드 10개 — 성공률·바뀐 로봇·경로 품질용(시간 열은 쓰지 말 것)
set -e
B=build/tools/run_benchmark
R=tools/results/multi_obstacle
O="--order fixed-first --reachability --rescue path --tiers 2 --order-restarts 3"
part=${1:-all}
if [ $part = all ] || [ $part = time ]; then
  for n in 1 3 5 10; do $B --large --agents 100,200 --repeats 15 --threads 1 --blocking-obstacles $n $O > $R/time_64_$n.csv 2>/dev/null; echo "time 64 $n $(date +%T)"; done
  for n in 1 3 5 10; do $B --huge --agents 300,500 --repeats 5 --threads 1 --blocking-obstacles $n $O > $R/time_128_$n.csv 2>/dev/null; echo "time 128 $n $(date +%T)"; done
fi
if [ $part = all ] || [ $part = quality ]; then
  for n in 1 3 5 10; do $B --large --repeats 100 --threads 10 --blocking-obstacles $n $O > $R/quality_64_$n.csv 2>/dev/null; echo "quality 64 $n $(date +%T)"; done
  for n in 1 3 5 10; do $B --huge --agents 300,500 --repeats 20 --threads 10 --blocking-obstacles $n $O > $R/quality_128_$n.csv 2>/dev/null; echo "quality 128 $n $(date +%T)"; done
fi
