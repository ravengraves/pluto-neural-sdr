# Sensitivity of the vectorless estimate to the default toggle rate (6.25% and 25%); read-only (no write_checkpoint).
lassign $argv dcp out
file mkdir $out
open_checkpoint $dcp
report_power -hierarchical_depth 20 -hier power -l 1000 -format xml -file $out/power_default_hier.xml
set_switching_activity -default_toggle_rate 6.25 -default_static_probability 0.5
report_power -hierarchical_depth 20 -hier power -l 1000 -file $out/power_tr6p25_hier.rpt
set_switching_activity -default_toggle_rate 25.0 -default_static_probability 0.5
report_power -hierarchical_depth 20 -hier power -l 1000 -file $out/power_tr25_hier.rpt
close_design
