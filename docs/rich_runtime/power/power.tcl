# Vectorless power of the routed checkpoint with Vivado defaults (default toggle rate 12.5%, static
# probability 0.5 on undriven inputs; no simulation activity). Read-only: no write_checkpoint.
# Run inside the Vivado 2025.2 environment:
#   vivado -mode batch -nolog -nojournal -source power.tcl -tclargs <system_top_routed.dcp> <out_dir>
lassign $argv dcp out
file mkdir $out
open_checkpoint $dcp
set f [open $out/settings.txt w]
puts $f "checkpoint $dcp"
puts $f "part [get_property PART [current_design]]"
foreach c [get_clocks] { puts $f "clock [get_property NAME $c] period_ns [get_property PERIOD $c]" }
close $f
report_power -hierarchical_depth 20 -hier all -l 1000 -file $out/power_default_hier.rpt
report_power -file $out/power_default.rpt
close_design
