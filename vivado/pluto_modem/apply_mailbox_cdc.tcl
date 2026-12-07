# Repair checkpoints placed with the earlier guarded XDC. After open_checkpoint,
# source this file once before optimization and routing. Fresh projects use the
# equivalent three direct timing constraints in kbnn_modem_constr.xdc.
set kbnn_first_stages {}
foreach name {accepted_sync lost_sync flush_sync lease_sync submit_sync ack_sync committed_sync mask_req_sync mask_ack_sync standby_sync} {
    set cells [get_cells -quiet -hier -regexp [format {.*kbnn_modem.*/%s_reg\[0\]} $name]]
    if {[llength $cells] != 1} {error "Expected one first-stage $name cell, found [llength $cells]"}
    lappend kbnn_first_stages {*}$cells
}
foreach name {u_boot_rx/profile submitted active_profile committed_axi} {
    set cells [get_cells -quiet -hier -regexp [format {.*kbnn_modem.*/%s_reg\[[0-9]+\]} $name]]
    if {[llength $cells] != 32} {error "Expected 32 cells for $name, found [llength $cells]"}
    set kbnn_bundle($name) $cells
}
set_false_path -to $kbnn_first_stages
set_max_delay -datapath_only 16.270 -from [concat $kbnn_bundle(u_boot_rx/profile) $kbnn_bundle(submitted)] -to [get_clocks rx_clk]
set_max_delay -datapath_only 10.000 -from $kbnn_bundle(active_profile) -to $kbnn_bundle(committed_axi)
puts "Applied mailbox CDC exceptions to [llength $kbnn_first_stages] first stages and both 32-bit handoff directions."
