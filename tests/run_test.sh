#!/bin/bash
# Runs ON THE BOARD, under: flock /tmp/board-test.lock -w 900 ./run_test.sh SECONDS "FEEDER ARGS" DEV...
# Stops only rkaiq_3A_server (the thing feeder replaces), then runs feeder + camtest and shows counters.
cd "$(dirname "$0")"
secs=$1; fargs=$2; shift 2
if pgrep -x pv >/dev/null; then echo "pv is running, not touching the cameras"; exit 1; fi
pid=$(pgrep -x rkaiq_3A_server)
[ -n "$pid" ] && { echo "stopping rkaiq_3A_server pid $pid"; sudo kill $pid; sleep 1; }
pgrep -x rkaiq_3A_server >/dev/null && { echo "rkaiq still running"; exit 1; }
sudo dmesg | tail -1 | sed 's/^\[ *\([0-9.]*\)\].*/\1/' > /tmp/feeder_t0
sudo ../rk-rawrd-feeder $fargs > /tmp/feeder.log 2>&1 &
sleep 1.5
timeout -k 5 $((secs + 15)) ../camtest -t $secs ${CAMTEST_ARGS:-} "$@"; echo "camtest rc=$?"
echo "--- counters"; sudo cat /proc/rkisp-vir0 /proc/rkisp-vir1 | grep -E "^rkisp|Interrupt|Input|Output|Isp|frame"; 
sudo grep -E "frame amount|fps|err count|over flow|size err|not active" /proc/rkcif_mipi_lvds
f=$(pgrep -x rk-rawrd-feeder); [ -n "$f" ] && ps -o pid,cputime,rss,args -p $f
sudo pkill -TERM -x rk-rawrd-feeder; sleep 1.5; pgrep -x rk-rawrd-feeder && echo "FEEDER DID NOT EXIT"
echo "--- feeder log"; tail -${LOGN:-40} /tmp/feeder.log
echo "--- dmesg"; sudo dmesg | awk -v t0="$(cat /tmp/feeder_t0)" -F'[][]' '$2+0 > t0+0' | grep -v 'rga:' | tail -${DMN:-40}
