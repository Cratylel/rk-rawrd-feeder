#!/bin/bash
# Fault-injection and soak suite. Runs ON THE BOARD, as root:   sudo tests/soak.sh [options] [TEST...]
#   -b BIN    feeder binary (default ../rk-rawrd-feeder)      -f FPS   (default 60)
#   -a "CMD"  camera application to run instead of camtest; it must stream until it is killed
#   -d SEC    length of the mipi and soak tests (default 60)  -l DIR   logs (default /tmp/feeder-soak)
#   -c "ARGS" extra feeder options
# Tests (default: all but soak): stream restart params resets readback sensor mipi ae wedge watchdog soak
# "sensor" and "mipi" write OV9281 registers over I2C and are skipped for other sensors.
# Ends with one line per check and "RESULT: PASS" or "RESULT: FAIL"; the exit code says the same.
cd "$(dirname "$0")" || exit 2
bin=../rk-rawrd-feeder; fps=60; app=; dur=60; log=/tmp/feeder-soak; extra=
while getopts b:f:a:d:l:c: o; do case $o in b) bin=$OPTARG;; f) fps=$OPTARG;; a) app=$OPTARG;; d) dur=$OPTARG;; l) log=$OPTARG;; c) extra=$OPTARG;; *) sed -n 2,11p "$0"; exit 2;; esac; done
shift $((OPTIND - 1))
[ $# -gt 0 ] && tests=("$@") || tests=(stream restart params resets readback sensor mipi ae wedge watchdog)
[ "$(id -u)" = 0 ] || { echo "run as root"; exit 2; }
[ -x "$bin" ] || { echo "$bin not found (-b)"; exit 2; }
for p in rkaiq_3A_server feeder rk-rawrd-feeder; do pgrep -x $p >/dev/null && { echo "$p is running, stop it first"; exit 2; }; done
mkdir -p "$log"; : > "$log/results.txt"
sock=$(mktemp -d)/ctrl.sock; fpid=; apid=
ctl() { "$bin" ctl -s "$sock" "$@"; }
val() { ctl stats | sed -n "s/^cam=$1 .* $2=\([^ ]*\).*/\1/p"; }                # val CAM COUNTER
sum() { local t=0 c; for c in $cams; do t=$((t + $(val "$c" "$1"))); done; echo $t; }
ok() { local w=$1; shift; if "$@"; then echo "PASS  $w"; else echo "FAIL  $w"; fi | tee -a "$log/results.txt"; }
ge() { awk -v a="${1:-x}" -v b="$2" 'BEGIN{exit !(a != "x" && a+0 >= b+0)}'; }
faults() { dmesg | grep -c "Page fault"; }
vb2() { dmesg | grep -c "driver bug"; }
start() {   # start NAME [feeder options]
	flog=$log/$1.feeder.log; shift
	# shellcheck disable=SC2086
	"$bin" --fps "$fps" --exposure 400 --gain 128 --report 5 --test-hooks --ctrl "$sock" $extra "$@" > "$flog" 2>&1 & fpid=$!
	for _ in $(seq 50); do ctl ping >/dev/null 2>&1 && return 0; sleep 0.1; done
	echo "feeder did not start:"; tail -5 "$flog"; return 1
}
stop() { app_off; [ -n "$fpid" ] && { kill "$fpid" 2>/dev/null; for _ in $(seq 60); do kill -0 "$fpid" 2>/dev/null || break; sleep 0.1; done; kill -9 "$fpid" 2>/dev/null; wait "$fpid" 2>/dev/null; }; fpid=; }
app_on() { if [ -n "$app" ]; then $app >> "$log/app.log" 2>&1 & else ../camtest -t 100000 $nodes >> "$log/app.log" 2>&1 & fi; apid=$!; sleep 2.5; }
app_off() { [ -n "$apid" ] && { kill "$apid" 2>/dev/null; for _ in $(seq 80); do kill -0 "$apid" 2>/dev/null || break; sleep 0.1; done; kill -9 "$apid" 2>/dev/null; wait "$apid" 2>/dev/null; sleep 0.7; }; apid=; }
healthy() { local h; for _ in $(seq "${1:-50}"); do h=$(ctl health 2>/dev/null); [ "$h" = ok ] && return 0; sleep 0.1; done; echo "      health: $h"; return 1; }
trap 'stop; rm -rf "$(dirname "$sock")"' EXIT
trap 'exit 130' INT TERM

"$bin" --list > "$log/cameras.txt" || { echo "no cameras"; exit 2; }
cams=$(awk '/^cam/ && !/no sensor/{print $2}' "$log/cameras.txt")
nodes=$(sed -n 's/.*mainpath \([^,]*\),.*/\1/p' "$log/cameras.txt")
ov=$(awk '/^cam/ && /ov9281/{split($NF,a,"-"); print $2 ":" a[1]}' "$log/cameras.txt")   # camera:i2c-bus
f0=$(faults); w0=$(vb2)

t_stream() {
	start stream || return 1; app_on; sleep 8
	for c in $cams; do
		ok "stream: cam$c runs at $(val "$c" fps) fps" ge "$(val "$c" fps)" "$(awk "BEGIN{print $fps*0.95}")"
		ok "stream: cam$c ISP latency p99 $(val "$c" isp_ms_p99) ms" ge "$(awk "BEGIN{print 2500/$fps}")" "$(val "$c" isp_ms_p99)"
	done
	ok "stream: healthy" healthy
	ok "stream: pairs reported" test "$(ctl pairs 5 2>/dev/null | wc -l)" -ge "$([ "$(echo $cams | wc -w)" -ge 2 ] && echo 1 || echo 0)"
}
t_restart() {
	start restart || return 1
	for _ in 1 2 3 4 5; do app_on; app_off; done
	for c in $cams; do ok "restart: cam$c saw 5 sessions" test "$(val "$c" sessions)" = 5; done
	app_on; ok "restart: healthy in the 6th" healthy
	[ -z "$app" ] && echo "      camtest STREAMON times: $(grep -o 'STREAMON ok in [0-9]*' "$log/app.log" | tail -12 | awk '{printf "%s ", $4}')ms"
}
t_params() {
	start params || return 1; app_on
	local a; a=$(sum params_sent)
	ctl set blc 300 >/dev/null; sleep 0.3; ctl set gamma off >/dev/null; sleep 0.3; ctl set gamma on >/dev/null; sleep 0.3; ctl set blc 256 >/dev/null; sleep 0.5
	ok "params: 4 updates per camera reached the driver" test $(($(sum params_sent) - a)) = $((4 * $(echo $cams | wc -w)))
	ok "params: exposure and gain can be set" eval 'ctl set exposure 300 >/dev/null && ctl set gain 64 >/dev/null && ctl get exposure | grep -q "value=300"'
	ok "params: bad input is refused" eval '! ctl set exposure 9999999 2>/dev/null && ! ctl set nonsense 1 2>/dev/null'
	ok "params: healthy" healthy
}
t_resets() {
	start resets || return 1; app_on
	for c in $cams; do for k in capture readback; do ctl reset $k "$c" >/dev/null; sleep 1.5; done; done
	for c in $cams; do ok "resets: cam$c did both" test "$(val "$c" restarts)$(val "$c" readback_resets)" = 11; done
	ok "resets: healthy" healthy
}
t_readback() {
	start readback || return 1; app_on
	for c in $cams; do
		ctl test stall-readback 1200 "$c" >/dev/null; sleep 1
		ok "readback: cam$c stall noticed" test "$(val "$c" stalls)" -ge 1
		ok "readback: cam$c recovers" healthy 60
		ok "readback: cam$c needed a readback reset" test "$(val "$c" readback_resets)" -ge 1
	done
}
t_sensor() {
	[ -n "$ov" ] || { echo "SKIP  sensor: no OV9281"; return; }
	start sensor || return 1; app_on
	for x in $ov; do
		python3 inject.py -n 1 --exact "${x#*:}" 0.1 2500 standby >> "$log/inject.log" 2>&1
		ok "sensor: cam${x%:*} standby for 2.5 s was noticed" test "$(val "${x%:*}" stalls)" -ge 1
		ok "sensor: cam${x%:*} recovers" healthy 60
	done
}
t_mipi() {
	[ -n "$ov" ] || { echo "SKIP  mipi: no OV9281"; return; }
	start mipi || return 1; app_on
	local pids=() x
	for x in $ov; do python3 inject.py "${x#*:}" 0.05 6 vc2 vc2 lpx pll size burst >> "$log/inject.log" 2>&1 & pids+=($!); done
	local t=0; while [ $t -lt "$dur" ]; do sleep 1; t=$((t + 1)); [ $(($(faults) - f0)) -gt 200 ] && { echo "      IOMMU fault storm, stopping"; break; }; done
	kill "${pids[@]}" 2>/dev/null; wait "${pids[@]}" 2>/dev/null
	echo "      $(grep -c '#' "$log/inject.log") injections: overruns=$(sum overruns) restarts=$(sum restarts) stalls=$(sum stalls) gaps=$(sum gaps)"
	ok "mipi: ran the full time" test $t -ge "$dur"
	ok "mipi: errors reached the feeder" test $(($(sum overruns) + $(sum gaps) + $(sum restarts))) -gt 0
	ok "mipi: healthy after it stops" healthy 100
	ok "mipi: log stayed short ($(wc -l < "$flog") lines)" test "$(wc -l < "$flog")" -lt $((200 + dur * 10))
}
t_ae() {
	start ae --ae --sync-exposure || return 1; app_on; sleep 5
	local a b; a=$(sum ae_steps); sleep 4; b=$(sum ae_steps)
	echo "      $(ctl stats | sed -n 's/^\(cam=[0-9]*\) .* \(exposure=.*\)/\1 \2;/p' | tr '\n' ' ')"
	ok "ae: settled ($((b - a)) steps in 4 s; keep the scene still)" test $((b - a)) -le 2
	ok "ae: same exposure and gain on all cameras" test "$(ctl stats | grep -o 'exposure=[0-9]* gain=[0-9]*' | sort -u | wc -l)" = 1
	ok "ae: healthy" healthy
}
t_wedge() {
	start wedge || return 1; app_on
	ctl test stall-readback 9000 >/dev/null; sleep 7.5
	ok "wedge: reported as failed" eval '! ctl health >/dev/null 2>&1'
	app_off; sleep 7
	ok "wedge: feeder re-initialized itself" grep -q "re-initializing" "$flog"
	ok "wedge: and is still the same process" kill -0 "$fpid"
	app_on; ok "wedge: streams again" healthy 80
}
t_watchdog() {
	start watchdog --watchdog 5 || return 1; app_on
	ctl test hang 20000 "$(echo $cams | cut -d' ' -f1)" >/dev/null
	local rc; ( sleep 12; kill -9 "$fpid" 2>/dev/null ) & local k=$!
	wait "$fpid"; rc=$?; kill $k 2>/dev/null; fpid=
	ok "watchdog: a hung thread ends the process with code 70 (got $rc)" test $rc = 70
	app_off
	start watchdog2 && app_on && ok "watchdog: a new feeder works" healthy 80
}
t_soak() {
	start soak || return 1; app_on; sleep "$dur"
	ctl stats | tee -a "$log/results.txt.soak"
	for c in $cams; do ok "soak: cam$c lost no frames in $dur s" test "$(val "$c" gaps)$(val "$c" overruns)$(val "$c" stalls)" = 000; done
	ok "soak: healthy" healthy
}

for t in "${tests[@]}"; do
	declare -F "t_$t" >/dev/null || { echo "unknown test $t"; exit 2; }
	"t_$t" || echo "FAIL  $t: could not start" | tee -a "$log/results.txt"
	stop
done
ok "no IOMMU page faults" test "$(faults)" = "$f0"
echo "      kernel \"driver bug\" lines: +$(($(vb2) - w0)) (possible on rkcif cameras, see README)"
if grep -q ^FAIL "$log/results.txt"; then echo "RESULT: FAIL ($(grep -c ^FAIL "$log/results.txt") of $(wc -l < "$log/results.txt") checks), logs in $log"; exit 1; fi
echo "RESULT: PASS ($(wc -l < "$log/results.txt") checks), logs in $log"
