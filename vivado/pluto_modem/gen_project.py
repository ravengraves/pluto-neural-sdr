#!/usr/bin/env python3
"""Generate the `pluto_kbnn` Vivado project inside third_party/adi-hdl/projects from the stock ADI
`pluto` project: removes the two FIR filter blocks, inserts kbnn_modem_top between the pack/unpack
cores and axi_ad9361, and maps its AXI-Lite slave at 0x43C00000 (the stock device tree's
mwipcore window). Run, then build with:

    cd third_party/adi-hdl/projects/pluto_kbnn && ADI_IGNORE_VERSION_CHECK=1 make
"""
from __future__ import annotations

import argparse
import os
import re
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PLUTO = os.path.abspath(os.path.join(HERE, "..", ".."))
HDL = os.path.join(PLUTO, "third_party", "adi-hdl")
SRC = os.path.join(HDL, "projects", "pluto")
DST = os.path.join(HDL, "projects", "pluto_kbnn")      # overridden by --variant

MODEM_SOURCES = [
    "rtl/axi/kbnn_axi_lite_regs.v",
    "rtl/modem/kbnn_agc.v",
    "rtl/modem/kbnn_modem_top.v",
]
# the full modem (MODEM_FULL = 1); ROM/hex files are passed as absolute paths through the top-level parameters
MODEM_FULL_SOURCES = [
    "rtl/ofdm/kbnn_rep_scramble.vh",
    "rtl/common/kbnn_recip.v", "rtl/common/kbnn_async_fifo.v", "rtl/crc/kbnn_crc.v",
    "rtl/ldpc/kbnn_ldpc_enc.v", "rtl/ldpc/kbnn_ldpc_dec.v",
    "rtl/modem/kbnn_tx_framer.v", "rtl/ofdm/kbnn_gold_ff.vh", "rtl/ofdm/kbnn_gold_seq.v", "rtl/ofdm/kbnn_re_mask.v", "rtl/mod/kbnn_qam_map.v", "rtl/modem/kbnn_tx_grid.v",
    "rtl/fft/kbnn_fft_mem.v", "rtl/fft/kbnn_fft_shared.v", "rtl/ofdm/kbnn_cp_insert.v", "rtl/modem/kbnn_tx_top.v",
    "rtl/ofdm/kbnn_cp_remove.v", "rtl/ofdm/kbnn_chan_eq.v", "rtl/sync/kbnn_cordic_atan.v", "rtl/sync/kbnn_nco_mixer.v",
    "rtl/sync/kbnn_sincos.v", "rtl/sync/kbnn_sc_sync.v", "rtl/mod/kbnn_llr_demap.v", "rtl/mod/kbnn_neural_llr.v", "rtl/modem/kbnn_rx_deframer.v",
    "rtl/xnor/kbnn_popcnt_pipe.v", "rtl/xnor/kbnn_dense_dot.v", "rtl/xnor/kbnn_thermo_enc.v", "rtl/xnor/kbnn_bnn_dense.v", "rtl/xnor/kbnn_plane_activation.v", "rtl/xnor/kbnn_bnn_dec.v",
    "rtl/modem/kbnn_rx_top.v", "rtl/modem/kbnn_modem_core.v", "rtl/modem/kbnn_tdd_ctl.v",
]


def main() -> None:
    global DST
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--variant", default="", help="'' (default shell) or 'lean': DAC DDS + ADC data-format blocks removed, "
                    "TDD engines (core-internal and external; not in the Pluto device tree) removed, DMA sync tied high")
    ap.add_argument("--synth-only", action="store_true", help="stop after synthesis and write a hierarchical utilisation report")
    ap.add_argument("--full", action="store_true", help="MODEM_FULL = 1: include the OFDM modem core (kbnn_modem_core) with ROM paths set")
    ap.add_argument("--debug-regs", action="store_true", help="keep the read-only debug registers 25-31 (DEBUG = 1; ~0.3 k LUT the full modem cannot spare on the Z7010)")
    args = ap.parse_args()
    name = "pluto_kbnn" + (f"_{args.variant}" if args.variant else "") + ("_full" if args.full else "")
    sources = MODEM_SOURCES + (MODEM_FULL_SOURCES if args.full else [])
    DST = os.path.join(HDL, "projects", name)
    os.makedirs(DST, exist_ok=True)
    for f in ("system_top.v", "system_constr.xdc"):
        shutil.copy(os.path.join(SRC, f), os.path.join(DST, f))
    # AGC (docs/TDD.md section 3.6): the AD9363 CTRL_IN[3:0] pins (gpio_ctl, PS GPIO 8..11 through the EMIO in the stock design) are
    # driven by the modem (kbnn_modem_top ctrl_in, block-design port kbnn_ctrl_in); the PS still reads them back on gpio_i[11:8]
    top = open(os.path.join(DST, "system_top.v")).read()
    for a, b in (("    .dio_t (gpio_t[13:0]),\n    .dio_i (gpio_o[13:0]),\n",
                  "    .dio_t ({gpio_t[13:12], 4'b0000, gpio_t[7:0]}),\n    .dio_i ({gpio_o[13:12], kbnn_ctrl_in, gpio_o[7:0]}),\n"),
                 ("  wire            iic_scl;\n", "  wire    [ 3:0]  kbnn_ctrl_in;\n  wire            iic_scl;\n"),
                 ("    .up_enable (gpio_o[15]),\n", "    .kbnn_ctrl_in (kbnn_ctrl_in),\n    .up_enable (gpio_o[15]),\n")):
        assert a in top, a
        top = top.replace(a, b)
    open(os.path.join(DST, "system_top.v"), "w").write(top)
    if args.variant == "lean":
        # no axi_iic_main in the lean shell (its SCL/SDA only reach the unpopulated PL_GPIO3/4 header pins)
        top = open(os.path.join(DST, "system_top.v")).read()
        for l in ("    .iic_main_scl_io (iic_scl),\n", "    .iic_main_sda_io (iic_sda),\n"):
            assert l in top, l
            top = top.replace(l, "")
        top = top.replace("assign pl_gpio4 = iic_scl;", "assign pl_gpio4 = 1'bz;   // no I2C core in the lean shell")
        top = top.replace("assign pl_gpio3 = iic_sda;", "assign pl_gpio3 = 1'bz;")
        open(os.path.join(DST, "system_top.v"), "w").write(top)
    # Makefile: new project name, drop the FIR deps, add our sources as deps
    mk = open(os.path.join(SRC, "Makefile")).read()
    mk = mk.replace("PROJECT_NAME := pluto", f"PROJECT_NAME := {name}")
    mk = "\n".join(l for l in mk.splitlines() if "fir_filter" not in l) + "\n"
    deps = "".join(f"M_DEPS += {os.path.relpath(os.path.join(PLUTO, s), DST)}\n" for s in sources)
    mk = mk.replace("LIB_DEPS += axi_ad9361", deps + "LIB_DEPS += axi_ad9361")
    open(os.path.join(DST, "Makefile"), "w").write(mk)

    # system_project.tcl: project name and added files
    sp = open(os.path.join(SRC, "system_project.tcl")).read()
    sp = sp.replace("adi_project_create pluto 0 {} \"xc7z010clg225-1\"", f"adi_project_create {name} 0 {{}} \"xc7z010clg225-1\"")
    files = "".join(f'  "{os.path.join(PLUTO, s)}" \\\n' for s in sources)
    files += f'  "{os.path.join(HERE, "kbnn_modem_constr.xdc")}" \\\n' 
    sp = sp.replace('adi_project_files pluto [list \\\n', f'adi_project_files {name} [list \\\n' + files)
    if args.synth_only:
        run = ("launch_runs synth_1 -jobs 4\nwait_on_run synth_1\nopen_run synth_1\n"
               f"report_utilization -hierarchical -hierarchical_depth 3 -file {os.path.join(PLUTO, 'vivado', 'build', name + '_synth_hier.rpt')}\n"
               f"report_utilization -file {os.path.join(PLUTO, 'vivado', 'build', name + '_synth_util.rpt')}\n")
    else:
        run = (# the modem's CDC false paths name cells inside the OOC IP: at top-level synthesis the IP is a black box and the
               # patterns match nothing (Vivado 12-180); apply the file at implementation only, after the IP XDCs
               "set_property USED_IN {implementation} [get_files kbnn_modem_constr.xdc]\n"
               "set_property PROCESSING_ORDER LATE [get_files kbnn_modem_constr.xdc]\n"
               "set_property strategy Performance_NetDelay_high [get_runs impl_1]\n"
               "set_property STEPS.PLACE_DESIGN.ARGS.DIRECTIVE Explore [get_runs impl_1]\n"   # dense design: Explore packs better than ExtraNetDelay_high

               # the full modem + lean shell is at the LUT limit of the xc7z010: area-directed synthesis of the modem
               # (its OOC run exists after adi_project_create) and area-directed opt_design
               "foreach r [get_runs system_*_synth_1] { set_property STEPS.SYNTH_DESIGN.ARGS.DIRECTIVE AreaOptimized_high $r }\n"
               # register retiming for the modem: the reciprocal's leading-one -> ROM address path is 14 LUT levels (-1.4 ns in build 9)
               "set_property STEPS.SYNTH_DESIGN.ARGS.RETIMING true [get_runs system_kbnn_modem_0_synth_1]\n"
               "set_property STEPS.OPT_DESIGN.ARGS.DIRECTIVE ExploreArea [get_runs impl_1]\n"
               # second opt pass merging control sets / equivalent drivers (the placer runs out of slices before LUTs)
               f"set_property STEPS.OPT_DESIGN.TCL.POST {os.path.join(HERE, 'post_opt.tcl')} [get_runs impl_1]\n"
               f"adi_project_run {name}")
    sp = sp.replace("adi_project_run pluto", run)
    open(os.path.join(DST, "system_project.tcl"), "w").write(sp)

    # system_bd.tcl: remove FIR instances and connections, insert the modem
    bd = open(os.path.join(SRC, "system_bd.tcl")).read()
    # trim unused axi_ad9361 datapath features (DC filter, IQ correction, user ports): fewer LUT/DSP, less congestion
    bd = bd.replace("ad_ip_parameter axi_ad9361 CONFIG.ADC_INIT_DELAY 21\n",
                    "ad_ip_parameter axi_ad9361 CONFIG.ADC_INIT_DELAY 21\n"
                    "ad_ip_parameter axi_ad9361 CONFIG.ADC_DCFILTER_DISABLE 1\n"
                    "ad_ip_parameter axi_ad9361 CONFIG.ADC_IQCORRECTION_DISABLE 1\n"
                    "ad_ip_parameter axi_ad9361 CONFIG.DAC_IQCORRECTION_DISABLE 1\n"
                    "ad_ip_parameter axi_ad9361 CONFIG.ADC_USERPORTS_DISABLE 1\n"
                    "ad_ip_parameter axi_ad9361 CONFIG.DAC_USERPORTS_DISABLE 1\n")
    bd = bd.replace("source $ad_hdl_dir/projects/common/xilinx/adi_fir_filter_bd.tcl\n", "")
    # TDD (docs/TDD.md section 4): the AD9363 ENABLE / TXNRX pins come from the modem (kbnn_tdd_ctl) instead of PS GPIO 15 / 16;
    # the block design's up_enable / up_txnrx ports stay (driven by system_top from the GPIOs) but connect to nothing
    for l in ("ad_connect  up_enable axi_ad9361/up_enable\n", "ad_connect  up_txnrx axi_ad9361/up_txnrx\n"):
        assert l in bd, l
        bd = bd.replace(l, "")
    if args.variant == "lean":
        bd = bd.replace("ad_ip_parameter axi_ad9361 CONFIG.ADC_INIT_DELAY 21\n",
                        "ad_ip_parameter axi_ad9361 CONFIG.ADC_INIT_DELAY 21\n"
                        "ad_ip_parameter axi_ad9361 CONFIG.DAC_DDS_DISABLE 1\n"
                        # ADC_DATAFORMAT must stay: ad_datafmt sign-extends the 12-bit two's-complement ADC data to 16 bits
                        # (disabled, the modem and the IIO raw stream saw 0..4095 with a 2048 "DC" -> no sync, every block bad)
                        "ad_ip_parameter axi_ad9361 CONFIG.TDD_DISABLE 1\n")
        # the TDD engine (0x7C440000) is not in the Pluto device tree: remove it, tie the DMA sync inputs high
        bd = bd.replace("source $ad_hdl_dir/library/axi_tdd/scripts/axi_tdd.tcl\n", "")
        # the Pluto is 1R1T (the device tree describes an AD9363 without 2rx-2tx); channels 2/3 of axi_ad9361 are never
        # used and the ADI adc/dds drivers read MODE_1R1T from the CONFIG register -> drop them (~0.5 k LUT)
        bd = bd.replace("ad_ip_parameter axi_ad9361 CONFIG.MODE_1R1T 0\n", "ad_ip_parameter axi_ad9361 CONFIG.MODE_1R1T 1\n")
        # no axi_iic_main: nothing is on the Pluto's I2C (PL_GPIO3/4 header pins); the device tree loses i2c@41600000
        # (fw/build/revc_lean.dtb, made by fw/make_frm.sh through fw/strip_pl_dt.py)
        i0 = bd.index("# iic\n")
        i1 = bd.index("ad_cpu_interrupt ps-15 mb-15 axi_iic_main/iic2intc_irpt\n") + len("ad_cpu_interrupt ps-15 mb-15 axi_iic_main/iic2intc_irpt\n")
        bd = bd[:i0] + bd[i1:]
        t0 = bd.index("# External TDD")
        t1 = bd.index("ad_connect axi_tdd_0/tdd_channel_2 axi_ad9361_dac_dma/sync\n") + len("ad_connect axi_tdd_0/tdd_channel_2 axi_ad9361_dac_dma/sync\n")
        bd = bd[:t0] + ("ad_ip_instance xlconstant const_one\nad_ip_parameter const_one CONFIG.CONST_VAL 1\n"
                        "ad_connect const_one/dout axi_ad9361_adc_dma/sync\nad_connect const_one/dout axi_ad9361_dac_dma/sync\n"
                        "ad_ip_instance xlconstant const_zero\nad_ip_parameter const_zero CONFIG.CONST_VAL 0\n"
                        "ad_connect const_zero/dout txdata_o\n") + bd[t1:]
        bd = bd.replace("ad_cpu_interconnect 0x7C440000 axi_tdd_0\n", "")
    drop_patterns = [
        r"ad_add_interpolation_filter[^\n]*\n[^\n]*\n",
        r"ad_add_decimation_filter[^\n]*\n[^\n]*\n",
        r"ad_ip_instance ilslice interp_slice\n",
        r"ad_ip_instance ilslice decim_slice\n",
        r"ad_connect axi_ad9361/l_clk rx_fir_decimator/aclk\n",
        r"ad_connect axi_ad9361/l_clk tx_fir_interpolator/aclk\n",
        r"ad_connect axi_ad9361/up_adc_gpio_out decim_slice/Din\n",
        r"ad_connect rx_fir_decimator/active decim_slice/Dout\n",
        r"ad_connect axi_ad9361/up_dac_gpio_out interp_slice/Din\n",
        r"ad_connect  tx_fir_interpolator/active interp_slice/Dout\n",
        r"ad_connect  cpack/fifo_wr_overflow axi_ad9361/adc_dovf\n",
    ]
    for p in drop_patterns:
        bd, n = re.subn(p, "", bd)
        if n == 0:
            print(f"warning: pattern not found: {p!r}", file=sys.stderr)
    # the whole ADC/DAC <-> pack/unpack wiring block is replaced
    start = bd.index("ad_connect axi_ad9361/adc_valid_i0 rx_fir_decimator/valid_in_0")
    end = bd.index("ad_connect axi_ad9361/up_adc_gpio_out") if "ad_connect axi_ad9361/up_adc_gpio_out" in bd else None
    end = bd.index("ad_connect  axi_ad9361/l_clk axi_ad9361_adc_dma/fifo_wr_clk")
    adds = "".join(f"add_files -norecurse {os.path.join(PLUTO, s)}\n" for s in sources)
    # include directory for `include "kbnn_gold_ff.vh" and the RTL-module parameters of the full modem
    adds += f"set_property include_dirs {os.path.join(PLUTO, 'rtl', 'ofdm')} [current_fileset]\n"
    full_params = ""
    if args.full:
        rtl = os.path.join(PLUTO, "rtl")
        # LDPC_P 16 (2026-10-29 refactor): half the decoder lanes (-1.3 k LUT, bit-exact); with the n_layers schedule it keeps up with
        # every MCS at max_iter 6 on continuous reception (vivado/build/agent_patches/refactor/REFACTOR_REPORT.md)
        full_params = ("set_property -dict [list CONFIG.MODEM_FULL {1} CONFIG.NSYM_FRAME {14} CONFIG.LDPC_P {16} "
                       f"CONFIG.DEBUG {{{1 if args.debug_regs else 0}}} "
                       # NOTE: no quotes inside the Tcl braces: {"path"} binds the parameter to the string "path" *with* the
                       # quote characters, and every $readmemh then fails (Synth 8-4445, ROMs silently all-zero on the board)
                       f"CONFIG.TW_DIR {{{rtl}/fft/twiddles/}} "
                       f"CONFIG.PROG_FILE {{{rtl}/ldpc/kbnn_ldpc_bg2_z64_prog.hex}} CONFIG.EDGE_FILE {{{rtl}/ldpc/kbnn_ldpc_bg2_z64_edges.hex}} "
                       f"CONFIG.TANH_FILE {{{rtl}/xnor/kbnn_tanh_q64.hex}}] "
                       "[get_bd_cells kbnn_modem]\n")
    modem_block = """# ---------------------------------------------------------------- kbnn modem (replaces the FIR filters)
""" + adds + """create_bd_cell -type module -reference kbnn_modem_top kbnn_modem
""" + full_params + """ad_connect axi_ad9361/l_clk kbnn_modem/clk
ad_connect axi_ad9361/rst   kbnn_modem/rst

# ADC side
foreach ch {i0 q0 i1 q1} {
  ad_connect axi_ad9361/adc_valid_$ch  kbnn_modem/adc_valid_$ch
  ad_connect axi_ad9361/adc_enable_$ch kbnn_modem/adc_enable_$ch
  ad_connect axi_ad9361/adc_data_$ch   kbnn_modem/adc_data_$ch
  ad_connect axi_ad9361/dac_valid_$ch  kbnn_modem/dac_valid_$ch
  ad_connect axi_ad9361/dac_enable_$ch kbnn_modem/dac_enable_$ch
  ad_connect axi_ad9361/dac_data_$ch   kbnn_modem/dac_data_$ch
}
ad_connect kbnn_modem/adc_dovf axi_ad9361/adc_dovf
ad_connect kbnn_modem/dac_dunf axi_ad9361/dac_dunf
ad_connect kbnn_modem/ensm_enable axi_ad9361/up_enable
ad_connect kbnn_modem/ensm_txnrx axi_ad9361/up_txnrx
create_bd_port -dir O -from 3 -to 0 kbnn_ctrl_in
ad_connect kbnn_modem/ctrl_in kbnn_ctrl_in

# cpack side
ad_connect axi_ad9361/l_clk cpack/clk
ad_connect axi_ad9361/rst cpack/reset
foreach i {0 1 2 3} {
  ad_connect kbnn_modem/cpack_enable_$i cpack/enable_$i
  ad_connect kbnn_modem/cpack_fifo_wr_data_$i cpack/fifo_wr_data_$i
}
ad_connect kbnn_modem/cpack_fifo_wr_en cpack/fifo_wr_en
ad_connect cpack/fifo_wr_overflow kbnn_modem/cpack_fifo_wr_overflow
ad_connect axi_ad9361_adc_dma/fifo_wr cpack/packed_fifo_wr

# upack side
ad_connect  axi_ad9361/l_clk tx_upack/clk
ad_connect  axi_ad9361/rst tx_upack/reset
foreach i {0 1 2 3} {
  ad_connect kbnn_modem/upack_enable_$i tx_upack/enable_$i
  ad_connect tx_upack/fifo_rd_data_$i kbnn_modem/upack_fifo_rd_data_$i
}
ad_connect kbnn_modem/upack_fifo_rd_en tx_upack/fifo_rd_en
ad_connect tx_upack/fifo_rd_underflow kbnn_modem/upack_fifo_rd_underflow
ad_connect tx_upack/s_axis  axi_ad9361_dac_dma/m_axis

# control
ad_connect sys_cpu_clk kbnn_modem/s_axi_aclk
ad_connect sys_cpu_resetn kbnn_modem/s_axi_aresetn
ad_cpu_interconnect 0x43C00000 kbnn_modem

"""
    bd = bd[:start] + modem_block + bd[end:]
    # the old block also contained the logic_or / cpack / upack clock connections; make sure no stale
    # references remain
    for stale in ("logic_or", "tx_fir_interpolator", "rx_fir_decimator", "interp_slice", "decim_slice"):
        for line in [l for l in bd.splitlines() if stale in l]:
            bd = bd.replace(line + "\n", "")
    open(os.path.join(DST, "system_bd.tcl"), "w").write(bd)
    print(f"generated {DST}")
    print("build: cd", DST, "&& PATH=/opt/Xilinx/2025.2/Vivado/bin:$PATH ADI_IGNORE_VERSION_CHECK=1 make")
    print("after the build: grep -l 'Synth 8-4445' " + os.path.join(DST, "*.runs/*/runme.log") + "  # must print nothing (ROM files found)")
    if args.synth_only:
        print("(synthesis only: reports in vivado/build/" + name + "_synth_*.rpt)")


if __name__ == "__main__":
    main()
