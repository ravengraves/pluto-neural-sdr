#!/usr/bin/env bash
# iverilog-compatible front end for Verilator 5 (--binary --timing): takes the same -g / -W / -I / -P / -D / -o / file arguments
# as the Makefile's iverilog lines; -o names the executable that vl_run.sh (the vvp stand-in) runs. The top module is the last
# file's first module (the testbench); objects go to <out>.obj/. VL_THREADS = model threads (default 1). 2-state: X / uninitialised state is 0 (as on the FPGA).
set -euo pipefail
out=a.out; top=""; args=(); files=()
while [ $# -gt 0 ]; do
    case "$1" in
        -o) out=$2; shift 2 ;;
        -g*|-W*) shift ;;
        -I) args+=("-I$2"); shift 2 ;;
        -I*|-D*) args+=("$1"); shift ;;
        -P) p=$2; args+=("-G${p#*.}"); shift 2 ;;
        -P*) p=${1#-P}; args+=("-G${p#*.}"); shift ;;
        *) files+=("$1"); shift ;;
    esac
done
tb=${files[${#files[@]}-1]}
top=$(sed -n 's/^[[:space:]]*module[[:space:]]\+\([A-Za-z0-9_]*\).*/\1/p' "$tb" | head -1)
obj=$out.obj; rm -rf "$obj"
command -v ccache >/dev/null && export OBJCACHE=ccache
verilator --binary --timing --threads "${VL_THREADS:-1}" --top-module "$top" -O3 --x-assign 0 --x-initial 0 -Wno-fatal -Wno-lint -Wno-style \
    -Wno-TIMESCALEMOD -Wno-INITIALDLY -Wno-MULTIDRIVEN --build-jobs "${VL_JOBS:-16}" -CFLAGS -O2 -CFLAGS -w \
    --Mdir "$obj" -o "$top" ${VL_EXTRA:-} "${args[@]}" "${files[@]}" > "$obj.log" 2>&1 || { tail -40 "$obj.log" >&2; exit 1; }
cp "$obj/$top" "$out"
