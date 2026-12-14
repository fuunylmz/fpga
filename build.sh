#!/bin/bash
set -eu
cd "$(dirname "$0")"
if ! command -v vivado >/dev/null; then
  set +u
  source "${VIVADO_SETTINGS:-/opt/Xilinx/2026.2/Vivado/settings64.sh}"
  set -u
fi
if [[ -z "${XILINXD_LICENSE_FILE:-}" && -f "$HOME/.Xilinx/Xilinx.lic" ]]; then
  export XILINXD_LICENSE_FILE="$HOME/.Xilinx/Xilinx.lic"
fi
build=$(mktemp -d "$PWD/build.XXXXXXXX")
cp src/*.v src/*.tcl src/*.xdc "$build/"
echo "Build $build"
cd "$build"
vivado -mode batch -source build_ddc.tcl
test -s out/ad9226_v41.bit && test -s out/ad9226_v41.hwh || exit 1
echo "V4.1 $build/out"
