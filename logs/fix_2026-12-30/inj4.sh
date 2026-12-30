cd /home/radxa/feeder; L=/home/radxa/feeder/logs
for k in vc vc2 size lpx tim; do echo "#### $k"; SAFE=1 INJECT="0 0.3 8 $k" ./glitch_test.sh 10 $L/inj4_old_$k none ./feeder_old 2>/dev/null | head -5; grep -oE "OVERRUN: up to [0-9]*" $L/inj4_old_$k/feeder.log | sort | uniq -c; done
