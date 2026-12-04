#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p build
if ! command -v iverilog >/dev/null; then
  echo "Instala Icarus Verilog (iverilog + vvp) para ejecutar esta bateria."
  exit 2
fi
for tb in tb_route_engine tb_fsm_intersection tb_top tb_uart; do
  echo "===== $tb ====="
  iverilog -g2005-sv -s "$tb" -o "build/$tb.vvp" rtl/*.v "tb/$tb.v"
  (cd build && vvp "$tb.vvp")
done
