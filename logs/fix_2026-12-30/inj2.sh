cd /home/radxa/feeder; L=/home/radxa/feeder/logs
SAFE=1 INJECT="0 0.12 2 pll" ./glitch_test.sh 60 $L/inj2_old none ./feeder_old
SAFE=1 INJECT="0 0.12 2 pll" ./glitch_test.sh 60 $L/inj2_new none ./feeder
