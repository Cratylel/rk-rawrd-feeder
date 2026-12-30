cd /home/radxa/feeder; L=/home/radxa/feeder/logs
SAFE=1 INJECT="0 0.03 6 vc2 vc2 vc lpx pll size tim" ./glitch_test.sh 60 $L/inj5_old none ./feeder_old 2>/dev/null
