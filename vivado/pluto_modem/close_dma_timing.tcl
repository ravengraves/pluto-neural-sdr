# Post-route physical optimization of the DMA-valid image; retain original clocks.
set root [file normalize [file join [file dirname [info script]] ../..]]
set run [file join $root third_party adi-hdl projects pluto_kbnn_lean_full pluto_kbnn_lean_full.runs impl_1]
open_checkpoint [file join $run system_top_routed.dcp]
phys_opt_design -directive AggressiveExplore
route_design -directive Explore
report_timing_summary -file [file join $run dma_valid_timing_summary.rpt]
report_utilization -file [file join $run dma_valid_utilization.rpt]
set setup [get_property SLACK [get_timing_paths -delay_type max -max_paths 1]]
set hold [get_property SLACK [get_timing_paths -delay_type min -max_paths 1]]
puts "DMA_VALID_TIMING setup=$setup hold=$hold"
write_checkpoint -force [file join $run system_top_dma_valid_closed.dcp]
if {$setup < 0 || $hold < 0} {error "DMA-valid design still fails timing; do not flash"}
write_bitstream -force [file join $run system_top_dma_valid.bit]
