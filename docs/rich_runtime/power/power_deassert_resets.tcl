# Vectorless power with all set/reset nets held at their inactive level (the operating state during the
# measurements); otherwise Vivado defaults. Read-only on the checkpoint (no write_checkpoint).
lassign $argv dcp out
file mkdir $out
open_checkpoint $dcp
set_switching_activity -deassert_resets
report_power -hierarchical_depth 20 -hier power -l 1000 -file $out/power_deassert_resets_hier.rpt
close_design
