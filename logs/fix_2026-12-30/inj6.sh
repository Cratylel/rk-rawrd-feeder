cd /home/radxa/feeder; L=/home/radxa/feeder/logs
SAFE=1 INJECT="0 0.04 6 vc2 vc2 lpx pll size burst" INJECT2="2 0.06 6 vc2 vc2 lpx pll size burst" ./glitch_test.sh 60 $L/inj6_old both ./feeder_old 2>/dev/null
