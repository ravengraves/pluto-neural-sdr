#!/bin/sh
# Build the Pluto register service and a host-native register simulator.
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
out="$here/../build"
mkdir -p "$out"
"${ZIG:-zig}" cc -target arm-linux-musleabihf -mcpu=cortex_a9 -static -std=c11 -O2 \
    -Wall -Wextra -Wno-unused-function -s "$here/kbnn_ctl.c" -o "$out/kbnn_ctl"
"${CC:-cc}" -std=c11 -D_DEFAULT_SOURCE -O2 -Wall -Wextra -Wno-unused-function \
    -DKBNN_SIM "$here/kbnn_ctl.c" -o "$out/kbnn_ctl_sim"
