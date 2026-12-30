cd /home/radxa/feeder; L=/home/radxa/feeder/logs
i() { SAFE=$1 FARGS="$4" INJECT="0 0.04 6 vc2 vc2 lpx pll size burst" INJECT2="2 0.06 6 vc2 vc2 lpx pll size burst" ./glitch_test.sh $2 $L/$3 both ./feeder 2>/dev/null; }
i 1 180 inj8_a; i 0 180 inj8_b; i 0 180 inj8_c; i 0 120 inj8_120fps "--fps 120 --exposure 400"
