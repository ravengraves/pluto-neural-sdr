# STEPS.OPT_DESIGN.TCL.POST hook (set by gen_project.py): a second opt_design pass that merges control sets and
# equivalent drivers. The full modem + lean shell is at ~94 % LUT of the xc7z010 and the placer fails on slice
# packing (one control set per slice) before it runs out of LUTs.
opt_design -control_set_merge -merge_equivalent_drivers
report_utilization -file [file join [pwd] system_top_utilization_post_opt2.rpt]
report_control_sets -file [file join [pwd] system_top_control_sets_post_opt2.rpt]
