#!/bin/bash
# Build and run the simulation tests on the development machine. V=1 shows the feeder's log, an argument selects tests by name.
# IQ_FILE=/path/to/ov9281_....json also checks a real rkaiq IQ file. SAN=1 builds with address/UB sanitizers.
set -e
cd "$(dirname "$0")/.."
out=$(mktemp -d); trap 'rm -rf "$out"' EXIT
gcc -g -O1 -Wall ${SAN:+-fsanitize=address,undefined} -idirafter uapi -o "$out/sim" tests/sim.c -lpthread -lm
"$out/sim" "$@"
