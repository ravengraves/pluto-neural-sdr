#!/usr/bin/env bash
# vvp stand-in for vl_compile.sh executables: `vl_run.sh [-N] <exe> [args]`
[ "${1:-}" = "-N" ] && shift
exe=$1; shift
case "$exe" in */*) ;; *) exe=./$exe ;; esac
exec "$exe" "$@"
