#!/usr/bin/env bash
# Run from a checkout with the Vivado environment loaded.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
export ADI_IGNORE_VERSION_CHECK=1 ADI_MAX_OOC_JOBS=${ADI_MAX_OOC_JOBS:-8} ADI_MAX_THREADS=${ADI_MAX_THREADS:-8}
proj=third_party/adi-hdl/projects/pluto_kbnn_lean_full
run="$proj/pluto_kbnn_lean_full.runs/impl_1"
mkdir -p build
python3 vivado/pluto_modem/gen_project.py --variant lean --full
if ! make -C "$proj"; then
    # ADI creates the routed checkpoint, then returns failure on negative slack.
    grep -q '^ERROR: Timing Constraints NOT met!' "$proj/pluto_kbnn_lean_full_vivado.log" || exit 1
    test -s "$run/system_top_routed.dcp"
fi
report="$run/system_top_timing_summary_routed.rpt"
bit="$run/system_top.bit"
if ! grep -q 'All user specified timing constraints are met' "$report"; then
    vivado -mode batch -source vivado/pluto_modem/close_dma_timing.tcl
    report="$run/dma_valid_timing_summary.rpt"
    bit="$run/system_top_dma_valid.bit"
fi
grep -q 'All user specified timing constraints are met' "$report"
(cd firmware && sha256sum -c SHA256SUMS)
python3 fw/repack_frm.py repack firmware/base/stock_v0.39.frm --dtb firmware/base/revc_lean.dtb=fdt@3 --bit "$bit" -o build/pluto.frm
cp "$report" build/timing.rpt
(cd build && sha256sum pluto.frm > pluto.frm.sha256)
