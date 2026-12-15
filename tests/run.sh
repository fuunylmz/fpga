#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -f "$tmp/path" "$tmp/fir41"; rmdir "$tmp"' EXIT
iverilog -Wall -g2012 -s fir41_tb -o "$tmp/fir41" src/zoom_ddc.v tests/fir_v40.v tests/fir41.sv
vvp "$tmp/fir41"
python3 tests/precision.py
iverilog -Wall -g2012 -s path_tb -o "$tmp/path" src/*.v tests/path.sv
vvp "$tmp/path"
python3 tests/check.py
python3 tests/weak.py
python3 tests/filter.py
bash tests/v4.sh
bash tests/v43.sh
python3 -B tests/listening44.py
