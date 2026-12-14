#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -f "$tmp/path"; rmdir "$tmp"' EXIT
python3 tests/precision.py
iverilog -Wall -g2012 -s path_tb -o "$tmp/path" src/*.v tests/path.sv
vvp "$tmp/path"
python3 tests/check.py
python3 tests/weak.py
python3 tests/filter.py
bash tests/v4.sh
