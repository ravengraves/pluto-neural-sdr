# FPGA floorplan by functional block

Module-colored placement of the routed compact-history firmware
(`firmware/pluto_tdd_compact_history.frm`, VERSION `0x0009ffff`, Vivado 2025.2,
XC7Z010-1CLG225C). The image closes timing with worst routed slack of
+0.204 ns setup and +0.021 ns hold, with all 4,400 slices occupied and 15,017
of 17,600 LUTs used.

![Major blocks](figures/pluto_floorplan_modules.png)

![Detail](figures/pluto_floorplan_detail.png)

Each slice, block RAM and DSP site takes the color of the block that owns
most of its placed leaf cells. Legend counts are placed leaf cells (LUT, FF,
carry, RAM and DSP primitives), not LUTs. Related parts share a hue: LDPC
decoder / deframer / encoder are blues, FFT core / banks purples, sync /
bootstrap / mixer / TDD greens, analog interface teals, host interface greys.
The pilot-history stage is the dark gold and the neural soft demapper (engine
and XNOR/popcount lanes) the lighter golds.

| Block | Placed leaf cells |
|---|---:|
| Analog interface (AD9361 core, pack / unpack) | 4,543 |
| Host interface (DMAs, AXI interconnect, SPI, PS glue) | 5,151 |
| Registers and fabric AGC | 3,002 |
| Time sync, bootstrap profile receiver, TDD controller | 4,117 |
| Shared FFT | 1,615 |
| Channel estimation and equalizer | 4,081 |
| Max-log LLR demapper and RX buffers | 2,087 |
| LDPC encoder, decoder, deframer | 5,372 |
| Pilot history and comb smoothing | 2,416 |
| Neural soft demapper (engine and popcount lanes) | 2,241 |
| Transmitter (framer, grid) | 1,996 |
| **Total** | **36,621** |

## Regenerating

From the Vivado build directory holding the routed checkpoint:

```sh
vivado -mode batch -nolog -nojournal -source vivado/floorplan/floorplan_dump.tcl \
  -tclargs <routed.dcp> build/floorplan
python vivado/floorplan/floorplan_plot.py --dump build/floorplan --out docs/figures \
  --fw pluto_tdd_compact_history
```

The Tcl script writes the placed cells, site coordinates and hierarchical
utilization; the Python script (NumPy and matplotlib) colors the die. Block
membership is decided by hierarchy-prefix rules in `floorplan_plot.py`; update
them when module instance names change.
