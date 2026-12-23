#!/bin/bash
# run_all.sh가 끝나기를 기다렸다가(끊겼으면 빠진 파일만 이어서) 요약을 만든다. 저장소 최상위에서: setsid nohup bash 이파일 <run_all PID> &
cd "$(dirname "$0")/../../.."
[ -n "$1" ] && while kill -0 "$1" 2>/dev/null; do sleep 10; done
B=build/tools/run_benchmark
R=tools/results/multi_obstacle
O="--order fixed-first --reachability --rescue path --tiers 2 --order-restarts 3"
# ROWS = 다 끝난 파일의 줄 수(머리글 1 + 맵 2 × 로봇 수 종류 × 반복). 끊겨서 줄이 모자란 파일은 다시 만든다.
go() { local f=$R/$1; shift; [ "$(python3 -c "import sys;print(sum(1 for _ in open(sys.argv[1])))" "$f" 2>/dev/null)" = "$ROWS" ] && return; "$B" "$@" $O > "$f.part" 2>/dev/null && mv "$f.part" "$f"; }
while pgrep -x run_benchmark >/dev/null; do sleep 5; done
ROWS=61
for n in 1 3 5 10; do go time_64_$n.csv --large --agents 100,200 --repeats 15 --threads 1 --blocking-obstacles $n; done
ROWS=21
for n in 1 3 5 10; do go time_128_$n.csv --huge --agents 300,500 --repeats 5 --threads 1 --blocking-obstacles $n; done
ROWS=801
for n in 1 3 5 10; do go quality_64_$n.csv --large --repeats 100 --threads 10 --blocking-obstacles $n; done
ROWS=81
for n in 1 3 5 10; do go quality_128_$n.csv --huge --agents 300,500 --repeats 20 --threads 10 --blocking-obstacles $n; done
python3 tools/analyze_multi_obstacle.py > $R/summary.md 2>&1
echo "끝 $(date '+%F %T')" > $R/DONE
