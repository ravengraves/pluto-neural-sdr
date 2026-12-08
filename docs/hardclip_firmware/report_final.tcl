set root /home/omni/code/pluto_hardclip_counter_20261208
set run "$root/third_party/adi-hdl/projects/pluto_kbnn_lean_full/pluto_kbnn_lean_full.runs/impl_1"
open_checkpoint "$run/system_top_routed.dcp"
report_utilization -file "$root/build/hardclip-utilization-routed.rpt"
report_utilization -hierarchical -hierarchical_depth 8 -file "$root/build/hardclip-hierarchy-routed.rpt"
set f [open "$root/build/hardclip-activation-cells.txt" w]
set cells [get_cells -quiet -hierarchical -filter {NAME =~ "*u_activation*"}]
set mem [get_cells -quiet -hierarchical -filter {NAME =~ "*u_activation*" && REF_NAME =~ "RAMB*"}]
set dsp [get_cells -quiet -hierarchical -filter {NAME =~ "*u_activation*" && REF_NAME =~ "DSP*"}]
puts $f "u_activation cells: [llength $cells]; RAMB cells: [llength $mem]; DSP cells: [llength $dsp]"
foreach c $cells {puts $f "[get_property NAME $c] [get_property REF_NAME $c]"}
close $f
close_design
exit
