# FPGA floorplan by functional block

Module-colored placement of the routed frame-profile firmware
(`firmware/pluto_tdd_frame_profile.frm`, VERSION `0x0007ffff`, Vivado 2025.2,
XC7Z010-1CLG225C). The image closes timing at +0.318 ns setup / +0.014 ns hold
on the 100 MHz processing clock and +0.097 ns on the AD9363 sample clock, with
4,399 of 4,400 slices occupied and 14,614 of 17,600 LUTs used.

![Major blocks](figures/pluto_floorplan_modules.png)

![Detail](figures/pluto_floorplan_detail.png)

Each slice, block RAM and DSP site takes the color of the block that owns
most of its placed leaf cells. Legend counts are placed leaf cells (LUT, FF,
carry, RAM and DSP primitives), not LUTs. Related parts share a hue: LDPC
decoder / deframer / encoder are blues, FFT core / banks purples, BNN engine /
wrapper golds, sync / bootstrap / mixer / TDD greens, analog interface teals,
host interface greys. The neural soft demapper is the dark gold (its tables
live in block RAM, so it owns few logic cells).

| Block | Placed leaf cells |
|---|---:|
| Analog interface (AD9361 core, pack / unpack) | 4,550 |
| Host interface (DMAs, AXI interconnect, SPI, PS glue) | 5,150 |
| Registers and fabric AGC | 2,964 |
| Time sync, bootstrap profile receiver, TDD controller | 4,062 |
| Shared FFT | 1,578 |
| Channel estimation and equalizer | 3,998 |
| LLR demapper and RX buffers | 1,967 |
| LDPC encoder, decoder, deframer | 5,350 |
| BNN engine and symbol-correction wrapper | 4,935 |
| Neural soft demapper | 191 |
| Transmitter (framer, grid) | 1,979 |
| **Total** | **36,724** |

## Regenerating

From the Vivado build directory holding the routed checkpoint:

```sh
vivado -mode batch -nolog -nojournal -source vivado/floorplan/floorplan_dump.tcl \
  -tclargs <routed.dcp> build/floorplan
python vivado/floorplan/floorplan_plot.py --dump build/floorplan --out docs/figures \
  --fw pluto_tdd_frame_profile
```

The Tcl script writes the placed cells, site coordinates and hierarchical
utilization; the Python script (NumPy and matplotlib) colors the die. Block
membership is decided by hierarchy-prefix rules in `floorplan_plot.py`; update
them when module instance names change.
