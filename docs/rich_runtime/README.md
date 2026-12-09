# RBD1 runtime compact-history receiver

Candidate source branch for the major-9 FPGA image. The original additive BNN
correction plane and the compiled soft-demapper table are removed from the
active receiver hardware. The released major-8 firmware and its measurements
remain available for reproduction.

## Receiver path

The raw 208-entry pilot channel table continues to drive the original phase and
noise tracker. On a full-band comb4 profile, the history stage retains the
phase-compensated half-delta between the new pilot and its previous same-comb
estimate. It builds the corrected channel table, applies a three-comb
`[1,2,1]/4` filter, and computes the metadata used by the frozen models.
The existing fixed-point interpolation, reciprocal, and equalizer consume this
table. Pilot history is cleared at each training symbol; same-comb differences
become eligible at data symbol 5. The network's nominal class-age feature
is modulo four, while raw channel rotation uses the existing TS-clamped age.

The runtime soft demapper sees the corrected axis and companion axis, corrected
reliability, local signed pilot changes, age and validity. All modulations use the
same 45-bit context encoding with signed neighboring pilot deltas, spatial
residual, drift and preceding-tone reliability. The 48-bit thermometer skip
and eight-neuron binary context layer form a 56-bit activation. The
phase-relative projection is omitted in the compact model. Four pipelined 64-bit XNOR/popcount
lanes evaluate the bipolar layer and signed-int8 output heads in bit planes.
Half-up integer rounding, sign restoration and signed6 saturation precede
the existing LDPC decoder.

Full band 0xff and comb4 (RS=0) are the validated input domains. Other bands
and pilot densities use the conventional demapper and raw channel path.
The 1,024-tone FIFO decouples the equalizer burst from the runtime engine.
It retains each tone's mask and modulation, and the next sync symbol waits
until the previous neural stream drains.

## Model loading and control

- Full-image VERSION major 9, register 61 identifies the RBD1 ABI
  (`0x52424431`).
- BNN_CTRL bit 0 enables history and spatial smoothing with max-log.
- Bit 2 enables the runtime neural demapper and its required history stage.
- The three modulation programs remain resident; the receiver selects the
  active model from the current modulation.
- The old additive plane image and compiled LLR table are incompatible with
  this ABI. Historical firmware uses its original loader and models.

See [model format, exports and loader](../../nn/models/compact_history/README.md).
The context/thermometer thresholds are part of the generated feature ABI;
weights and the layer descriptors are loadable without rebuilding. A
changed feature schema requires regenerating the RTL and rebuilding.

## Verification on teto-00

The standalone engine checks random/boundary vectors, captured features,
integer signed head bitplanes, model readback and layer relocation.
The complete equalizer-to-engine test replays one 13-symbol training capture
per modulation, selected by capture metadata, with natural-order FFT I/Q.
It compares all corrected I/Q, reliability, channel context, encoded binary
inputs and signed6 outputs with the frozen training reference.

| Modulation | Corrected data tones | LLR tones | Engine output span (clocks) | CE start to last LLR (clocks) |
|---|---:|---:|---:|---:|
| QPSK | 7,436 | 7,436 | 5,710 | 8,305 |
| 16-QAM | 7,436 | 7,436 | 7,994 | 10,592 |
| 64-QAM | 7,436 | 7,436 | 10,278 | 12,876 |

There were zero mismatches and zero engine FIFO overflows in 22,308 tones.
The compact streaming-window history prepass used 1,872 clocks for
each capture symbol. The complete captured-symbol equalizer used at most
3,198 clocks. The intermediate adjusted-channel RAM and phase-relative
projection arithmetic were removed. Additional registered rotation/filter stages preserve the 100 MHz timing budget. The engine output spans cover 571
intervals. The worst CE-start to final LLR latency in these captures was
128.76 microseconds at 100 MHz, below the requested 130 microseconds.
The OFDM symbol interval
is 14,270 processing clocks at 100 MHz.

Generate the replay fixtures from the existing sealed training experiment in
Omni (the original experiment must have its dataset and replay dependencies):

```sh
python sim/golden/generate_rich_capture.py --experiment "$EXPERIMENT" --output "$VECTORS"
make -C sim rich_capture VECTORS="$VECTORS"
for mod in 0 1 2; do make -C sim neural MOD="$mod"; done
```

The replay fixture seeds the first recorded raw table because the stored
frame begins at data symbol 1. Full-link simulations exercise the normal
sync-symbol initialization and actual modem byte stream. The compact candidate recovered all 40 offered payload segments per modulation in order, with no engine FIFO
overflow or RX overrun. The 64-QAM test counted 28 bad blocks in addition
to its 40 received segments under the synthetic channel's calibration.

The compact candidate also passed the live-profile AXI regression, inherited
header and slot ownership checks, and the complete full-band 64-QAM
three-radio multicast simulation with all model banks preloaded on each
radio. The NR decoded 135 matching segments from each UE, and each UE
decoded 409 from the NR and 135 from the other UE. All three reported zero
CRC-bad blocks, zero TX underruns, and zero rich FIFO overflows. The runtime
engine emitted 59,488/119,190/119,171 tones, respectively. Model decisions
were frozen during the prior training experiment and these fixtures use
training captures only.

[Regression logs](verification/) contain the captured replay, three link tests,
multicast and AXI profile checks.

## Routed implementation and complete image

Vivado 2025.2 successfully placed and routed the XC7Z010 at 100 MHz.
All constrained setup, hold and pulse-width endpoints passed.

| Resource | Used | Available | Utilization |
|---|---:|---:|---:|
| Slices | 4,400 | 4,400 | 100% |
| LUTs | 15,017 | 17,600 | 85.3% |
| Registers | 15,655 | 35,200 | 44.5% |
| BRAM tiles | 51.5 | 60 | 85.8% |
| DSP48 | 62 | 80 | 77.5% |
| Worst setup slack | +0.204 ns | | |
| Worst hold slack | +0.021 ns | | |

The full firmware is [pluto_tdd_compact_history.frm](../../firmware/pluto_tdd_compact_history.frm),
SHA256 `618b3a7d73dd23ca0f2ff2326f80dafa7ff127a1d6eea76e7cf5de7863be9611`.
See the [routed report](firmware/system_top_timing_summary_routed.rpt)
and [utilization](firmware/compact_utilization_routed.rpt).
The compact receiver is a separate major-9 image. Historical images and models
remain available.


## Physical commissioning

B and C were flashed with the SHA-verified complete major-9 image and each
read back all 912 resident program words. A remained on the previously
qualified major-8 image.

The two boards exchanged independently seeded 256-byte UDP datagrams on the
906 MHz full-band comb4, E20, six-iteration, 1x repeat link, about 2 m apart.
Each setting offered 200 packets per sender over two seconds at −12 dB TX
hardware gain. These strong-link windows are a commissioning test.

| Modulation | RX mode | NR to UE (received/200) | UE to NR (received/200) | Bad/observed blocks (both directions) |
|---|---|---:|---:|---:|
| QPSK | off | 181 | 200 | 0/10,382 |
| QPSK | history | 188 | 200 | 0/10,379 |
| QPSK | compact | 192 | 200 | 0/10,396 |
| 16-QAM | off | 183 | 200 | 0/21,719 |
| 16-QAM | history | 187 | 200 | 0/21,709 |
| 16-QAM | compact | 184 | 200 | 0/21,713 |
| 64-QAM | off | 197 | 200 | 0/32,144 |
| 64-QAM | history | 198 | 200 | 0/32,177 |
| 64-QAM | compact | 196 | 200 | 1/32,178 |

The compact decoder was active in every enabled phase, with verified source
tags and exact payload bytes, zero RX overruns, zero TX underruns and zero
engine FIFO overflows. These single strong-link windows establish the new
image and model execute on two actual radios. They do not establish a
statistical BLER gain. At completion B and C were returned to MODE 0,
both enables off, with all 912 model words read back again.

[Raw measurements](bench/results.json), [compact CSV](bench/results.csv),
[reproducible test](bench/smoke.py), and [flash and readback logs](firmware/).
