#!/bin/sh
# Host tests of the hardware watchdog's register writes, the time limits and the service for watchdogd.
set -eu
H=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
W=$(mktemp -d)
trap 'rm -rf "$W"' EXIT
for name in watchdog_host watchdog_service; do
    /usr/bin/clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined \
        -I "$H/../../platform/bcm2712" -I "$H/../../drivers/power" -I "$H/../../kernel/runtime" \
        -I "${1:?missing kernel object directory}" "$H/${name}_test.cpp" -o "$W/$name"
    "$W/$name"
done
