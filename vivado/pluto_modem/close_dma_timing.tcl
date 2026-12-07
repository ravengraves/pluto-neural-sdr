# Recover timing using the original clocks and the routed or optimized checkpoint.
set root [file normalize [file join [file dirname [info script]] ../..]]
set run [file join $root third_party adi-hdl projects pluto_kbnn_lean_full pluto_kbnn_lean_full.runs impl_1]
foreach checkpoint {system_top_routed.dcp system_top_opt.dcp} {
    open_checkpoint [file join $run $checkpoint]
    if {$checkpoint eq "system_top_opt.dcp"} {place_design -directive Explore}
    phys_opt_design -directive AggressiveExplore
    route_design -directive Explore
    set setup [get_property SLACK [get_timing_paths -delay_type max -max_paths 1]]
    set hold [get_property SLACK [get_timing_paths -delay_type min -max_paths 1]]
    puts "DMA_VALID_TIMING input=$checkpoint setup=$setup hold=$hold"
    if {$setup >= 0 && $hold >= 0} {
        report_timing_summary -file [file join $run dma_valid_timing_summary.rpt]
        report_utilization -file [file join $run dma_valid_utilization.rpt]
        write_checkpoint -force [file join $run system_top_dma_valid_closed.dcp]
        write_bitstream -force [file join $run system_top_dma_valid.bit]
        return
    }
    close_design
}
error "Implementation misses timing on the original clocks."
