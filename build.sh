#!/bin/bash
# Cross-compile rk-rawrd-feeder and camtest for arm64. Override CC to use another compiler
# (or CC=gcc for a build on the board itself).
set -e
cd "$(dirname "$0")"
CC=${CC:-/home/wojtek/source/tracker-bsp/.toolchains/12.3.rel1/arm-gnu-toolchain-12.3.rel1-x86_64-aarch64-none-linux-gnu/bin/aarch64-none-linux-gnu-gcc}
$CC -O2 -Wall -Wextra -idirafter uapi -o rk-rawrd-feeder src/feeder.c src/topo.c src/iq.c src/ae.c src/ctrl.c -lpthread -lm
$CC -O2 -Wall -Wextra -o camtest camtest.c
echo "built rk-rawrd-feeder and camtest"
