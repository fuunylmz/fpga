#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -f "$tmp/cond"; rmdir "$tmp"' EXIT
iverilog -Wall -g2012 -s condition_tb -o "$tmp/cond" src/rx_condition.v tests/condition42.sv
vvp "$tmp/cond"
python3 -B tests/api42.py
python3 tests/signal42.py
