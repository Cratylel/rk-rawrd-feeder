#!/bin/bash
# Runs ON THE BOARD: flock -w 900 /tmp/board-test.lock ./glitch_test.sh SECONDS LOGDIR [wifi|dd|both|none] [FEEDER_BIN] [SAFE=1]
# feeder + pv sideload while provoking MIPI glitches (forced Wi-Fi scans every 5 s and/or 4 dd loops on /dev/shm).
# Every second it logs the ISP IOMMU interrupt count and how often the ISP's raw writer had no buffer queued
# (rawwr2 "frameloss": the driver then points it at its dummy buffer). Page faults arriving continuously for
# 3 s = storm: the app started here is stopped, which resets the ISP and ends the storm.
# INJECT="BUS PERIOD_S HOLD_MS [KIND..]" (env): also disturb that sensor with inject.py (bus 0 = vir0, 2 = vir1).
# SAFE=1 (env): keep the IOMMU interrupt off CPU0 during the test, so a storm doesn't take the network down.
cd "$(dirname "$0")"; secs=$1; log=$2; mode=${3:-wifi}; bin=${4:-../rk-rawrd-feeder}; mkdir -p "$log"
pgrep -x rkaiq_3A_server && exit 1; pgrep -x pv && exit 1; pgrep -x rk-rawrd-feeder && exit 1
irq=$(awk -F: '/fdff1a00.iommu/{print $1+0}' /proc/interrupts)
old=$(cat /proc/irq/$irq/smp_affinity)
[ "${SAFE:-0}" = 1 ] && echo 8 | sudo tee /proc/irq/$irq/smp_affinity >/dev/null
t0=$(cut -d' ' -f1 /proc/uptime)
sudo $bin --fps 60 --exposure 850 --gain 128 --report 10 ${FARGS:-} > "$log/feeder.log" 2>&1 & sleep 1.5
timeout -k 20 $((secs + 40)) /home/radxa/pv-test/pv --no-rkaiq --stage sideload --fps 60 --warmup 5 --duration $secs \
	--rknn /home/radxa/pv-test/tiny.rknn > "$log/app.log" 2>&1 & app=$!
sleep 6; kids=()
if [ $mode = wifi ] || [ $mode = both ]; then
	while kill -0 $app 2>/dev/null; do sudo iw dev wlan0 scan trigger 2>>"$log/scan_err.log" && echo "$(cut -d' ' -f1 /proc/uptime)" >> "$log/scans.log"; sleep 5; done & kids+=($!)
fi
if [ $mode = dd ] || [ $mode = both ]; then
	for i in 1 2 3 4; do while kill -0 $app 2>/dev/null; do dd if=/dev/zero of=/dev/shm/gt$i bs=1M count=64 2>/dev/null; done & kids+=($!); done
fi
inj=()
[ -n "$INJECT" ] && { sudo python3 ./inject.py $INJECT > "$log/inject.log" 2>&1 & inj+=($!); }
[ -n "$INJECT2" ] && { sudo python3 ./inject.py $INJECT2 > "$log/inject2.log" 2>&1 & inj+=($!); }
cnt() { awk '/fdff1a00.iommu/{print $2+$3+$4+$5}' /proc/interrupts; }
p=$(cnt); n=0; storm=0
while kill -0 $app 2>/dev/null; do
	sleep 1; c=$(cnt)
	echo "$(cut -d' ' -f1 /proc/uptime) iommu_irq=+$((c-p)) $(sudo awk '/rawwr2/{sub(/.*frameloss:/,"raw_dummy:");sub(/\)/,"");print}' /proc/rkisp-vir0) load=$(cut -d' ' -f1 /proc/loadavg)" >> "$log/counters.log"
	if [ $((c-p)) -gt 20 ]; then n=$((n+1)); else n=0; fi; p=$c
	[ $n -ge 3 ] && { storm=1; echo "IOMMU STORM, stopping the app" >> "$log/counters.log"; kill $app; sleep 8; kill -9 $app 2>/dev/null; break; }
done
[ ${#inj[@]} -gt 0 ] && sudo kill "${inj[@]}" 2>/dev/null
wait $app; rc=$?
[ ${#kids[@]} -gt 0 ] && wait "${kids[@]}" 2>/dev/null; rm -f /dev/shm/gt[1-4]
sudo pkill -TERM -x "$(basename $bin | cut -c1-15)"; sleep 3
[ "${SAFE:-0}" = 1 ] && echo $old | sudo tee /proc/irq/$irq/smp_affinity >/dev/null
sudo journalctl -k -o short-monotonic --no-pager | awk -v t=$t0 -F'[][]' '$2+0>t' | grep -v rga: > "$log/dmesg.log"
{
echo "mode=$mode secs=$secs app_rc=$rc storm=$storm iommu_irqs_now=$(cnt)"
echo "scans=$(cat $log/scans.log 2>/dev/null | wc -l) mipi_err=$(grep -cE 'MIPI error|csi2-hw ERR' $log/dmesg.log) page_faults=$(grep -c 'Page fault' $log/dmesg.log) vb2_warn=$(grep -c 'driver bug' $log/dmesg.log) timeouts=$(grep -cE 'timeout|return error' $log/dmesg.log)"
last() { grep "stream stop" $log/feeder.log | grep -o "$1=[0-9]*" | cut -d= -f2 | awk "{s+=\$1}END{print s+0}"; }   # the log is rate-limited, the counters are not
echo "overruns=$(last overruns) stalls=$(last stalls) max_raw_dummy=$(grep -o 'raw_dummy:[0-9]*' $log/counters.log | cut -d: -f2 | sort -n | tail -1)"
echo "resets: $(grep -oE "vir[01]: (RUNAWAY|no frames|no first frame|ISP stuck|requested)" $log/feeder.log | sort | uniq -c | tr -s " \n" " ;")  injections=$(cat $log/inject*.log 2>/dev/null | grep -c "#")"
grep -E "stream stop" $log/feeder.log
grep -E "frames=|dropped|STALE|missed" $log/app.log | cut -c1-200 | tail -6
} | tee "$log/summary.txt"
