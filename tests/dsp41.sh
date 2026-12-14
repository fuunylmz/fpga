#!/bin/bash
# Optional XC7 comparison. Stop before LUT mapping, after DSP inference.
set -eu
cd "$(dirname "$0")/.."
for top in fir_v40 zoom_fir; do
    limit=4
    if [[ $top == fir_v40 ]]; then limit=12; fi
    "${YOSYS:-yosys}" -p "read_verilog src/zoom_ddc.v tests/fir_v40.v; synth_xilinx -family xc7 -top $top -run :map_luts; check -assert; stat; select -assert-count $limit t:DSP48E1"
    echo "PASS $top: $limit DSP48E1"
done
