#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -f "$tmp/monitor" "$tmp/reader"; rmdir "$tmp"' EXIT
iverilog -Wall -g2012 -s v4_tb -o "$tmp/monitor" src/*.v tests/v4.sv
vvp "$tmp/monitor"
cc -Wall -Wextra -Werror tests/reader.c -pthread -lm -o "$tmp/reader"
"$tmp/reader"
python3 -B tests/telemetry_test.py
