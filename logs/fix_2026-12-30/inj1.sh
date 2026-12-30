cd /home/radxa/feeder; L=/home/radxa/feeder/logs
for k in pll standby mipi lane; do echo "##### OLD $k"; SAFE=1 INJECT="0 0.5 3 $k" ./glitch_test.sh 15 $L/inj_old_$k none ./feeder_old | head -6; done
