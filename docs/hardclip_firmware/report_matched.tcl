set root /home/omni/code
set relative third_party/adi-hdl/projects/pluto_kbnn_lean_full/pluto_kbnn_lean_full.runs/impl_1
set output "$root/pluto_hardclip_multicast_20261208/build"
open_checkpoint "$root/pluto_multicast_aligned_20261208/$relative/system_top_dma_valid_closed.dcp"
report_utilization -file "$output/aligned-tanh-utilization-routed.rpt"
report_utilization -hierarchical -hierarchical_depth 8 -file "$output/aligned-tanh-hierarchy-routed.rpt"
close_design
exit
