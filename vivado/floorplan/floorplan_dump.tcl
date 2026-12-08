# Dump the placement of a routed Pluto checkpoint for the module-coloured floorplan figure (floorplan_plot.py).
# Usage (inside the omni container, same environment as build_remote.sh):
#   vivado -mode batch -source floorplan_dump.tcl -tclargs <routed.dcp> <out_dir>
# Writes cells.tsv (leaf cell, primitive, site), sites.tsv (every slice/BRAM/DSP site with RPM grid position and
# clock region), util_hier.rpt and info.tsv. Read-only on the checkpoint. (After robodogoo tools/default_chip/floorplan_dump.tcl.)
lassign $argv dcp out
file mkdir $out
open_checkpoint $dcp
set cells [get_cells -hierarchical -filter {IS_PRIMITIVE && LOC != ""}]
set f [open $out/cells.tsv w]
puts $f "name\tref\tsite"
foreach n [get_property NAME $cells] r [get_property REF_NAME $cells] l [get_property LOC $cells] { puts $f "$n\t$r\t$l" }
close $f
set sites [get_sites {SLICE_* RAMB36_* RAMB18_* DSP48_*}]
set f [open $out/sites.tsv w]
puts $f "site\ttype\trpm_x\trpm_y\tclock_region"
foreach s $sites t [get_property SITE_TYPE $sites] x [get_property RPM_X $sites] y [get_property RPM_Y $sites] cr [get_property CLOCK_REGION $sites] { puts $f "$s\t$t\t$x\t$y\t$cr" }
close $f
report_utilization -hierarchical -hierarchical_depth 6 -file $out/util_hier.rpt
set f [open $out/info.tsv w]
puts $f "part\t[get_property PART [current_design]]"
puts $f "top\t[get_property TOP [current_design]]"
puts $f "checkpoint\t$dcp"
close $f
