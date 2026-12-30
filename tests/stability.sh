#!/bin/bash
# Runs ON THE BOARD: flock -w 900 /tmp/board-test.lock ./stability.sh SECONDS FPS LOGDIR -- APP ARGS...
# feeder + any camera app (which must not start rkaiq itself), with counters sampled every 30 s.
cd "$(dirname "$0")"; secs=$1; fps=$2; log=$3; shift 4; mkdir -p "$log"
pgrep -x pv >/dev/null && { echo "pv running"; exit 1; }
p=$(pgrep -x rkaiq_3A_server); [ -n "$p" ] && { sudo kill $p; sleep 1; }
t0=$(cut -d' ' -f1 /proc/uptime)
sudo ../rk-rawrd-feeder --fps $fps --exposure 850 --gain 128 --report 30 > $log/feeder.log 2>&1 & sleep 1.5
timeout -k 10 $((secs + 60)) "$@" > $log/app.log 2>&1 & app=$!
f=$(pgrep -x rk-rawrd-feeder)
# SCAN=N: force a Wi-Fi scan every N s (known trigger of MIPI glitches under load)
[ -n "$SCAN" ] && while kill -0 $app 2>/dev/null; do sudo iw dev wlan0 scan trigger 2>/dev/null; sleep $SCAN; done &
while kill -0 $app 2>/dev/null; do
	sleep 30
	echo "$(cut -d' ' -f1 /proc/uptime) isp0=$(sudo awk '/Interrupt/{print $2,$3}' /proc/rkisp-vir0) isp1=$(sudo awk '/Interrupt/{print $2,$3}' /proc/rkisp-vir1)" \
	     "cif=$(sudo awk '/frame amount/{print $2}' /proc/rkcif_mipi_lvds) cif_err=$(sudo awk -F: '/all err count/{print $2}' /proc/rkcif_mipi_lvds)" \
	     "soc=$(cat /sys/class/thermal/thermal_zone0/temp) feeder_ticks=$(awk '{print $14+$15}' /proc/$f/stat) load=$(cut -d' ' -f1 /proc/loadavg)" >> $log/counters.log
done
wait $app; echo "app rc=$?" >> $log/counters.log
sudo pkill -TERM -x rk-rawrd-feeder; sleep 2
sudo journalctl -k -o short-monotonic --no-pager | awk -v t=$t0 -F'[][]' '$2+0>t' | grep -v rga: > $log/dmesg.log
echo done >> $log/counters.log
