set root /home/omni/code
set relative third_party/adi-hdl/projects/pluto_kbnn_lean_full/pluto_kbnn_lean_full.runs/impl_1/system_top_routed.dcp
set output "$root/pluto_hardclip_multicast_20261208/build"
foreach {name design} {legacy pluto_multicast_20261208 hardclip pluto_hardclip_multicast_20261208} {
    open_checkpoint "$root/$design/$relative"
    report_utilization -file "$output/$name-utilization-routed.rpt"
    report_utilization -hierarchical -hierarchical_depth 8 -file "$output/$name-hierarchy-routed.rpt"
    set f [open "$output/$name-activation-cells.txt" w]
    set tanh [get_cells -quiet -hierarchical -filter {NAME =~ "*tanh_rom*"}]
    set clip [get_cells -quiet -hierarchical -filter {NAME =~ "*u_activation*"}]
    puts $f "tanh_rom cells: [llength $tanh]"
    foreach c $tanh {puts $f [get_property NAME $c]}
    puts $f "u_activation cells: [llength $clip]"
    foreach c $clip {puts $f [get_property NAME $c]}
    close $f
    close_design
}
exit
