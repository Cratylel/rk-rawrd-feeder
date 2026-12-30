cd "$(dirname "$0")" || exit 1; pgrep -x rkaiq_3A_server && exit 1; pgrep -x pv && exit 1
sudo ../rk-rawrd-feeder --fps 60 --exposure 850 --gain 128 --report 0 >/tmp/scan_f.log 2>&1 & sleep 1.5
sudo timeout 160 iw event -t > /tmp/scan_ev.log 2>&1 &
timeout 170 /home/radxa/pv-test/pv --no-rkaiq --stage sideload --fps 60 --warmup 5 --duration 140 --rknn /home/radxa/pv-test/tiny.rknn > /tmp/scan_app.log 2>&1 & app=$!
sleep 6; c() { sudo dmesg | grep -cE "MIPI error|csi2-hw ERR"; }
a=$(c); sleep 60; b=$(c); echo "no forced scans, 60s: $((b-a)) error lines, scans so far: $(grep -c started /tmp/scan_ev.log)"
for i in $(seq 12); do sudo iw dev wlan0 scan trigger; sleep 5; done
d=$(c); echo "forced scans, 60s: $((d-b)) error lines, scans: $(grep -c started /tmp/scan_ev.log)"
wait $app
off=$(python3 -c "import time;print(time.time()-time.monotonic())")
echo "scan start (monotonic):"; awk -F: -v o=$off '/started/{printf "%.2f ",$1-o}' /tmp/scan_ev.log; echo
sudo pkill -TERM -x rk-rawrd-feeder; sleep 1; cat /tmp/scan_f.log
grep -E "frames=|dropped|flips|STALE|missed" /tmp/scan_app.log | cut -c1-200 | tail
sudo dmesg | tail -60 | grep -E "Page fault|bandwidth|simult" | head
