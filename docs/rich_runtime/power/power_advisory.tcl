# Power constraints advisory for the routed checkpoint; read-only (no write_checkpoint).
lassign $argv dcp out
file mkdir $out
open_checkpoint $dcp
report_power -advisory -file $out/power_advisory.rpt
close_design
