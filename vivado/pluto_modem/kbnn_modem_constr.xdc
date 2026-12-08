# kbnn_modem clock-domain crossings (sample clock l_clk/rx_clk <-> AXI clock clk_fpga_0). Register cells now sit in generate
# scopes (u_regs/g_reg[n].wr_regs_reg[...]), so the patterns must not require a "/" right before wr_regs_reg.
# Status counters are read as snapshots (any bit skew is acceptable) and control registers are
# quasi-static (changed while the data path is idle), so these crossings are declared false paths.
set_false_path -from [get_cells -hier -regexp {.*kbnn_modem.*/(rx_samples|tx_samples|adc_valid_cnt|dac_valid_cnt|dunf_seen|dovf_seen)_reg.*}] \
               -to   [get_cells -hier -regexp {.*kbnn_modem.*/s_axi_rdata_reg.*}]
set_false_path -from [get_cells -hier -regexp {.*kbnn_modem.*wr_regs_reg.*}] \
               -to   [get_cells -hier -regexp {.*kbnn_modem.*/(addr_s1|mode_s1|tone_inc_s1|tone_amp_s1|rx_shift_s1|sync_cfg_s1|sync_ctl_s1|txm_s1|rxm_s1|tcfg_s1|ttim_s1|bcfg_s1|acfg_s1)_reg.*}]

# Full modem core (MODEM_FULL = 1): sample clock (rx_clk) <-> processing clock (clk_fpga_0) crossings.
# Buffer hand-overs use toggle
# synchronisers (*_s1 first flop), the byte FIFO uses Gray pointers, the MCS
# controls are quasi-static and re-registered in the processing clock (mod_p1 ...), status counters are
# read as snapshots.
set_false_path -to [get_cells -hier -regexp {.*kbnn_modem.*/(ctog_s1|gtog_s1|atog_s1|rtog_s1|wtog_s1)_reg.*}]
set_false_path -to [get_cells -hier -regexp {.*kbnn_modem.*/(wq1_rptr_gray|rq1_wptr_gray)_reg.*}]
set_false_path -to [get_cells -hier -regexp {.*kbnn_modem.*/(mod_p1|e_blocks_p1|max_iter_p1|rep_p1)_reg.*}]
set_false_path -from [get_cells -hier -regexp {.*kbnn_modem.*/(frames_synced|cfo_inc|rx_overruns|tx_underruns|blocks_sent|idle_blocks|symbols_built)_reg.*}] \
               -to   [get_cells -hier -regexp {.*kbnn_modem.*/s_axi_rdata_reg.*}]
set_false_path -from [get_cells -hier -regexp {.*kbnn_modem.*wr_regs_reg.*}] \
               -to   [get_cells -hier -regexp {.*kbnn_modem.*/(mcs_s1|rxmcs_s1)_reg.*}]
# RX symbol index of a buffer (sample clock) is read in the processing clock after the buffer's toggle hand-over
set_false_path -from [get_cells -hier -regexp {.*kbnn_modem.*/rsym_reg.*}] -to [get_cells -hier -regexp {.*kbnn_modem.*/symq_reg.*}]

# Debug registers 25-31 (v0x0003_0001) snapshot sample-clock state into the AXI read mux: every rx_clk ->
# s_axi_rdata path is a snapshot read (bit skew acceptable), not a synchronous transfer.
set_false_path -from [get_clocks rx_clk] -to [get_cells -hier -regexp {.*kbnn_modem.*/s_axi_rdata_reg.*}]

# TDD ENSM pins (sample clock) -> axi_ad9361 up_enable / up_txnrx (sampled on its up_clk = clk_fpga_0, then resynchronised into l_clk
# inside axi_ad9361_cmos_if): level signals that change once per slot edge, a sample period of skew is part of LEAD / TAIL
set_false_path -from [get_cells -hier -regexp {.*kbnn_modem.*/u_tdd/ensm_(enable|txnrx)_reg.*}]
# AGC CTRL_IN pulses (sample clock) -> AD9363 pins: asynchronous inputs (UG-570: >= 2 ClkRF high / low, here 4 samples)
set_false_path -from [get_cells -hier -regexp {.*kbnn_modem.*/u_agc/p_(hi|up)_reg.*}]
# per-slot RX scaling table (register 32 SLOT_RX, AXI-clock LUTRAM) read in the sample clock: quasi-static
set_false_path -from [get_cells -hier -regexp {.*kbnn_modem.*/slot_rx_tab_reg.*}] -to [get_clocks rx_clk]

# The bootstrap and command event mailboxes hold their data beyond the
# receiving clock's synchronizer latency. Keep the local pipeline stages
# timed. Only the first flip-flop captures an asynchronous event or level.
set_false_path -to [get_cells -hier -regexp {.*kbnn_modem.*/(accepted_sync|lost_sync|flush_sync|lease_sync|submit_sync|ack_sync|committed_sync|mask_req_sync|mask_ack_sync|standby_sync)_reg\[0\]}]

# Bound the two bundled-data handoffs to one receiving clock period.
set_max_delay -datapath_only 16.270 -from [get_cells -hier -regexp {.*kbnn_modem.*/(u_boot_rx/profile|submitted)_reg\[[0-9]+\]}] -to [get_clocks rx_clk]
set_max_delay -datapath_only 10.000 -from [get_cells -hier -regexp {.*kbnn_modem.*/active_profile_reg\[[0-9]+\]}] -to [get_cells -hier -regexp {.*kbnn_modem.*/committed_axi_reg\[[0-9]+\]}]
