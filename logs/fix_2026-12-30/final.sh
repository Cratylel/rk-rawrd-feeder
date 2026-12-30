cd /home/radxa/feeder; L=/home/radxa/feeder/logs
for n in 1 2 3; do ./wifi_scan_test.sh > $L/fin_scan$n.log 2>&1; cp /tmp/scan_f.log $L/fin_scan${n}_feeder.log; cp /tmp/scan_app.log $L/fin_scan${n}_app.log; sudo dmesg | grep -c "Page fault" >> $L/fin_scan$n.log; sleep 2; done
for f in feeder_old feeder; do for fps in 60 120; do echo "== $f $fps"; sudo ./$f --fps $fps --exposure 400 --gain 128 --report 0 > /tmp/lat_f.log 2>&1 & sleep 1.5; sudo ./camtest -t 20 /dev/video8 /dev/video18; sudo pkill -TERM -x $f; sleep 2; tail -2 /tmp/lat_f.log; done; done > $L/fin_latency.log 2>&1
sudo nmcli radio wifi off
./stability.sh 60 60 $L/fin_side60 -- /home/radxa/pv-test/pv --no-rkaiq --stage sideload --fps 60 --warmup 5 --duration 60 --rknn /home/radxa/pv-test/tiny.rknn
./stability.sh 1800 60 $L/fin_T8 -- /home/radxa/pv-test/pv --no-rkaiq --stage all --fps 60 --warmup 10 --duration 1800 --rknn /home/radxa/pv-test/tiny.rknn
sudo nmcli radio wifi on
echo ALLDONE
