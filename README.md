# Pluto TDD neural modem

A bidirectional UDP radio link for experimenting with learned receivers on
ADALM-Pluto Rev.C hardware. The modem runs in the Zynq FPGA and supports QPSK,
16-QAM and 64-QAM at 7.68 MS/s, with OFDM, LDPC coding and time-division
duplexing. Multiple radios can share a channel using disjoint transmit slots.

**Current release:** [compact-history firmware](firmware/pluto_tdd_compact_history.frm)
(VERSION `0x0009ffff`, RBD1 ABI). It replaces the old additive I/Q correction
plane and compiled LLR tables with a causal pilot-history equalizer and a
programmable four-lane neural soft demapper. The three modulation programs
can be loaded and verified in FPGA RAM without rebuilding the image.

The receiver can run in three modes: conventional equalization and max-log
demapping, pilot-history equalization with max-log demapping, or pilot-history
equalization with neural demapping. The learned path requires full band
(`0xff`) and comb4 pilots (`RS=0`); other profiles use the conventional path.

**Start here:** [Getting started](#getting-started) · [Current design and
validation](docs/rich_runtime/README.md) · [Models and loader](nn/models/compact_history/README.md)
· [Results](#results)

The prior major-8 hardclip release is tagged `pre-compact-history`. Its
[qualification](docs/hardclip_firmware/README.md) and older benchmark results
are retained for comparison and rollback. The major-7/8 model formats are
not interchangeable with current RBD1 programs.

## Contents

- [Architecture](#architecture)
- [FPGA resources](#fpga-resources)
- [Neural receiver models](#neural-receiver-models)
- [Results](#results)
- [Getting started](#getting-started)
- [Usage](#usage)
- [Repository layout](#repository-layout)
- [Reproducing the figures](#reproducing-the-figures)
- [License](#license)


## Architecture

![TX and RX engine pipeline](docs/figures/modem_engine.png)

The transmit and receive chains share one memory-based radix-2 FFT on the
100 MHz processing clock. The figure shows the sample-clock side (AD9363
interface, synchronization, mixer, cyclic-prefix (CP) handling) and the
processing side (equalizer, neural stages, LDPC decoder) with their per-symbol
clock budgets. The TDD controller releases each frame at its slot boundary, and per-radio slot
masks select which slots a radio may transmit in, which is how TDMA is built on
the same controller.
The bootstrap receiver decodes the frame profile from the sync symbol, so a UE
needs no out-of-band configuration.

See also:
[Live control and register interface](docs/LIVE_CONTROL.md) ·
[NR frame profile, bring-up and qualification](docs/neural_llr/frame_profile/README.md)

## FPGA resources

![Floorplan colored by major functional block](docs/figures/pluto_floorplan_print_modules.png)

Routed placement of the compact-history firmware
(`firmware/pluto_tdd_compact_history.frm`, VERSION `0x0009ffff`) on the XC7Z010
by major functional block. Each slice, block RAM and DSP site is colored by the
block owning most of its placed cells. Legend counts are placed leaf cells, and
dashed boxes are clock regions. The pilot-history stage and the neural soft
demapper are the two gold blocks.

Post-route utilization of that image, covering the whole design including the
Analog Devices (ADI) shell. Slices, not LUTs, are the binding resource: every
slice on the die holds at least one cell. Within the design, the pilot-history
stage uses 1,122 LUTs, 765 registers, 4.5 BRAM tiles and 4 DSPs, and the neural
demapper engine uses 1,244 LUTs, 515 registers, 6.5 BRAM tiles and no DSP.

See also: [Detail floorplan and per-block cell counts](docs/FLOORPLAN.md)

| Resource | Used | Available | Used % |
|---|---:|---:|---:|
| Slices | 4,400 | 4,400 | 100 |
| Slice LUTs | 15,017 | 17,600 | 85.3 |
| Registers | 15,655 | 35,200 | 44.5 |
| Block RAM tiles (36 Kb) | 51.5 | 60 | 85.8 |
| DSP48E1 | 62 | 80 | 77.5 |
| Worst setup / hold slack | +0.204 / +0.021 ns | | |

The figures come from the Vivado 2025.2 post-route reports of this image: [utilization](docs/rich_runtime/firmware/compact_utilization_routed.rpt), [timing](docs/rich_runtime/firmware/system_top_timing_summary_routed.rpt), [per-module utilization](docs/rich_runtime/firmware/compact_hierarchy_routed.rpt). Reports for the earlier major-7 and major-8 images remain in [docs/vivado_reports](docs/vivado_reports/) and [docs/hardclip_firmware](docs/hardclip_firmware/README.md).

## Neural receiver models

**Pilot-history stage.** Before equalization, each of the 208 comb-pilot
channel estimates is averaged with its previous observation (rotated by the
measured phase drift) and smoothed with a `[1,2,1]/4` filter across neighboring
pilots. The stage uses only past and current symbols, and it records the
per-pilot change, age and filter residual for the demapper.

**Neural soft demapper.** One small binary network per modulation, run once
for the I axis and once for the Q axis of every equalized sample. A 48-bit
thermometer code of the axis magnitude goes straight to the output layer.
Fifteen features of the sample and its local pilot history are encoded as 45
context bits and read by eight binary neurons. A signed 8-bit output layer,
selected by Gray-bit pair and reliability bin, maps the 56-bit activation to
6-bit soft values for the LDPC decoder. The FPGA evaluates the model at run
time on four 64-bit XNOR/popcount lanes (10, 14 or 18 clocks per subcarrier for
QPSK, 16-QAM, 64-QAM); the loaded programs are 501, 813 and 1,125 bytes.
[Runtime design and verification](docs/rich_runtime/README.md) ·
[Model format and loader](nn/models/compact_history/README.md)

![Pilot-history soft demapper model and runtime engine](docs/figures/soft_demapper.png)

The earlier symbol-correction plane and compiled lookup-table demapper belong
to the major-7 and major-8 images; their models and figure
(`docs/figures/model_fold.png`) remain in the repository.

Model files are under `nn/models/`. Training and export are described in
[Usage](#usage).

### Training and validation

![Training and validation of the compact pilot-history soft demapper](docs/figures/compact_history_training_validation.png)

Compact pilot-history soft demapper (the models in
`nn/models/compact_history`). Top: decoded block error rate on fixed probes of
48 blocks per capture (2,304 blocks) from the training and validation splits at
the three recorded checkpoints; the circled checkpoint is the one kept (step 512
for QPSK and 16-QAM, step 128 for 64-QAM). Bottom: block error rate on the full
validation split at each of the eight transmit-gain levels, in a bit-exact
replay of the recorded captures. Over the full validation split, failed blocks
went from 2,398 (conventional) to 671 (pilot history, max-log) to 228 (pilot
history, neural demapper) of 8,448 for QPSK, 5,877 to 2,087 to 1,623 of 17,664
for 16-QAM, and 6,906 to 3,477 to 2,960 of 26,112 for 64-QAM. A learned
per-axis table without the pilot-context neurons gives 231, 1,639 and 2,950, so
the context neurons themselves change the count by less than 1%.
[Plot data](docs/training/compact_history_validation.json) ·
[Plot script](docs/training/plot_compact_history.py)

The plots below are from the earlier plane-based receivers.

![Training and validation loss of the symbol-correction plane](docs/figures/plane_training_validation.png)

Historical recorded Keras history of the symbol-correction plane
(4,448,559 training and 633,765 validation subcarrier groups, loss = mean
squared error plus 8 × bit cross-entropy). Validation loss was lowest after the
first epoch and rose afterwards while training loss kept falling slowly, so the
checkpoint kept is epoch 1; early stopping ended the run at epoch 7. On
the validation set that checkpoint improves error vector magnitude from
−4.02 dB to −4.51 dB.

![Validation BLER of the neural soft demapper at its recorded checkpoints](docs/figures/soft_demapper_training_validation.png)

Historical recorded checkpoints of the neural soft demapper
(`nn/models/bidirectional_waterfall`). `nn/train_waterfall_receiver.py`
fine-tunes it for 64 steps per modulation and scores exact LDPC block errors on
the validation captures at steps 0, 4, 16, 32 and 64; no training loss is
recorded. The curve is validation BLER with both stages on, as the change from
the starting model. The checkpoint kept is the scored step with the fewest
validation block errors: step 16 for QPSK and 64-QAM, and step 0 (the starting
model) for 16-QAM. Data: `docs/training/soft_demapper_selection.json`.

## Results

The current compact-history release was commissioned bidirectionally on two
radios across all three modulations. These strong-link checks verify model
residency and operation, not a statistical BLER improvement. See the
[commissioning results](docs/rich_runtime/README.md#physical-commissioning).
Unless marked compact-history, the BLER and training results below are
historical major-7/8 results.


Results are reported as aggregate throughput and as block error rate (BLER),
the fraction of received blocks that fail to decode. In receiver-mode names and
commands, "decoder" refers to the neural soft demapper and "plane" to the
symbol-correction plane.

### Equal-airtime hard-clip multicast waterfall

The historical major-8 hardclip firmware was tested in both directions at 906 MHz on the 2 m bench. Five repetitions covered nine transmit gains per modulation and all four combinations of plane and soft-demapper enables. Each radio sent 200 randomized UDP packets per two-second window. Enabling both stages lowered mean 16-QAM BLER from **0.59% to 0.29% downlink** and **3.87% to 2.62% uplink**. Uplink 64-QAM worsened from **35.46% to 36.54%**. The paired 95% intervals included zero for QPSK in both directions and for downlink 64-QAM.

![Hard-clip BLER versus transmit gain in both directions](docs/neural_llr/multicast_duplex/hardclip/duplex_tx_gain.svg)

![Hard-clip BLER versus measured pilot SNR in both directions](docs/neural_llr/multicast_duplex/hardclip/duplex_pilot_snr.svg)

At weak signal, packets can be lost before the decoder counts a block. The packet-loss figure includes those outages. [Measured means, standard deviations and paired intervals](docs/neural_llr/multicast_duplex/README.md) · [Packet loss versus TX gain](docs/neural_llr/multicast_duplex/hardclip/duplex_udp_delivery.pdf) · [All campaigns (CSV)](docs/results.csv) · [Validation training curves](docs/training/activation_ablation_raw/hardclip_training.pdf) · [Previous-model comparison](docs/neural_llr/tuned_tanh_comparison/README.md)

### Three-radio TDMA throughput

In the three-radio benchtop test, one base radio (NR) and two user radios (UE1,
UE2), about 1 m apart, share a single 906 MHz channel by TDMA. The two-radio
BLER and SNR tests below used about 2 m spacing. The NR owns slot 0 and the UEs own
the later slots of a repeating superframe, so the downlink and both uplinks run
concurrently without collisions. With 64-QAM, the test reached **9.01 ± 1.37 Mbit/s aggregate UDP payload goodput** across five
independently restarted 15-second runs, with 9 Mbit/s offered per sender. The
highest run reached 10.78 Mbit/s. The aggregate counts the shared downlink once
and includes both uplinks. Mean per-path UDP loss reached 82.2% under
saturation. With equal 2/2/2 frame allocations and both neural stages enabled,
the three radios delivered **10.14 ± 1.24 Mbit/s aggregate** over five runs.

On the compact-history image (major 9) with the same 2/2/2 allocation, five
paired 15-second runs averaged **10.84 ± 0.27 Mbit/s aggregate with the neural
demapper on** and 10.83 ± 0.34 Mbit/s with it off (64-QAM, 768 coded bits per
block, six LDPC iterations, 1,200-byte datagrams, 9 Mbit/s offered per sender).
The paired difference is +0.015 Mbit/s with a standard deviation of 0.51, so
this shows the neural demapper sustains the full 64-QAM rate, not a throughput
gain. [Per-run results](docs/rich_runtime/throughput/results.csv) ·
[Setup](docs/rich_runtime/throughput/setup.json)

See also:
[Per-link throughput, loss and reproduction command](docs/neural_llr/frame_profile/README.md#three-radio-64-qam-throughput) ·
[Equal-frame comparison](docs/neural_llr/frame_profile/README.md#equal-transmit-allocation)

### Benchtop BLER by receiver mode

![Mean on-air BLER by receiver mode, modulation and transmit power](docs/neural_llr/frame_profile/bler_fixed_gain_replication.svg)

Two benchtop radios approximately 2 m apart ran **51 or 52 repetitions per setting** at the nine selected gains (n = 52 for QPSK, n = 51 for 16-QAM and 64-QAM). These merge four sessions: ten runs in the first fixed-gain replication, 21 in the extended fixed-gain session, and 20 or 21 from the two pilot-SNR sweeps below, which include the same gains. Bars show mean block error rate (BLER). Red whiskers show ±1 bootstrap standard error of the mean (10,000 resamples of the runs). Each power panel uses its own vertical scale. At low TX power, switching both neural stages on changed mean BLER from 21.52% to 17.37% for QPSK, from 22.26% to 19.23% for 16-QAM, and from 24.28% to 38.68% for 64-QAM. The paired 95% interval (both on minus both off, in percentage points) is −7.50 to −0.79 for QPSK, −6.39 to +0.32 for 16-QAM and +9.07 to +19.71 for 64-QAM, so the stages help QPSK, hurt 64-QAM, and are inconclusive for 16-QAM. The channel was better during the SNR sweeps (both-off BLER of 5–8% at the low gains, against 31–37% in the fixed-gain sessions), so the bars blend two operating points; the paired differences are the more reliable comparison. [Vector PDF](docs/neural_llr/frame_profile/bler_fixed_gain_replication.pdf) · [All runs (CSV)](docs/results.csv) · [Means, standard deviations and paired intervals](docs/neural_llr/frame_profile/bler_confidence.csv) (subset `merged_51_52`; `fixed_31` holds the fixed-gain sessions alone) · [Per-subset tables](docs/neural_llr/frame_profile/README.md#extended-fixed-gain-replication) · [Conference paper (PDF)](reports/conference/paper.pdf)

The figure is drawn by `docs/neural_llr/frame_profile/plot_bler_fixed_gain.py` from the per-run values of the `fixed_gain` and `pilot_snr` campaigns in `docs/results.csv`. `--fixed-only` draws the 31 fixed-gain repetitions alone, and `--write-confidence` rewrites the `merged_51_52` rows.

![On-air BLER versus measured pilot SNR for all four receiver modes](docs/neural_llr/frame_profile/bler_snr_waterfall.svg)

A second campaign logged a pilot-based SNR estimate with every measurement: 2,196 two-second windows over nine TX gains per modulation, grouped into 0.5 dB bins. Each point is pooled BLER in one bin. Red whiskers show ±1 bootstrap standard error (10,000 resamples of whole windows). An open triangle marks a bin with no block errors. Bins with fewer than three windows are omitted.

| Modulation | Pilot SNR (dB) | Both off | Soft demapper only | Plane only | Both on |
|---|---|---:|---:|---:|---:|
| QPSK | 5.0–5.5 | 6.06% | 2.96% | 8.46% | 4.69% |
| 16-QAM | 11.0–11.5 | 3.28% | 3.05% | 1.36% | 0.53% |
| 64-QAM | 16.0–16.5 | 1.14% | 2.49% | 0.92% | 2.39% |

At high SNR, both-off BLER stayed near 10⁻⁴ (2.0 × 10⁻⁴ above 13 dB for 16-QAM, 3.5 × 10⁻⁴ above 18.5 dB for 64-QAM), while both-on gave 0 errors in 1.27 million blocks and 6 errors in 0.95 million blocks over the same ranges. Those thresholds were chosen after looking at the curves and all data come from one pair of radios, so treat the floor difference as an observation to confirm.

The figure is drawn by `docs/neural_llr/frame_profile/plot_bler_snr_waterfall.py` from `bler_snr_phases.csv`. [Method and session details](docs/neural_llr/frame_profile/README.md#bler-versus-measured-pilot-snr) · [Vector PDF](docs/neural_llr/frame_profile/bler_snr_waterfall.pdf) · [Phase measurements (CSV)](docs/neural_llr/frame_profile/bler_snr_phases.csv) · [Plain version without whiskers](docs/neural_llr/frame_profile/bler_vs_snr.pdf)

**Original five-run gain-selection sweep**

Two benchtop radios approximately 2 m apart used fixed frame profiles on
firmware `0x0007ffff`. The four receiver modes enable neither neural stage
(both off), only the soft demapper (soft demapper only), only the symbol-correction
plane (plane only), or both. The measurements proceeded in three steps:

1. A baseline-only scout and two four-mode calibration passes showed the BLER
   transition shifting over time.
2. A wider five-gain sweep used five fresh runs at every gain and all four
   receiver modes.
3. For each modulation, three increasing gains were selected from that sweep:
   those whose mean both-off BLER had the smallest squared deviation from 50%,
   30% and 10%. Selection used only the both-off results, and every run and
   receiver mode at each chosen gain was retained.

Because the operating points were selected using the same measurements that
are reported here, they are descriptive, not independent. The table reports
measured BLER (%) as mean ± sample standard deviation (percentage points) over
five runs at each setting.

![On-air BLER by modulation, TX gain and receiver mode. The complete data table follows.](docs/neural_llr/frame_profile/bler_receiver_modes.svg)

[Download results.csv](docs/results.csv) · [Fixed-gain runs, standard deviations and paired intervals](docs/neural_llr/frame_profile/README.md#fixed-gain-replication)

<details>
<summary>View the numerical table</summary>

| Modulation | Power | TX gain (dB) | Both off | Soft demapper only | Plane only | Both on |
|---|---|---:|---:|---:|---:|---:|
| QPSK | low | -32 | 38.83 ± 36.51 | 17.84 ± 21.55 | 39.18 ± 37.52 | 24.68 ± 24.01 |
| QPSK | medium | -31 | 19.83 ± 44.12 | 20.25 ± 43.76 | 20.04 ± 44.14 | 16.86 ± 36.59 |
| QPSK | high | -30 | 15.99 ± 35.66 | 11.18 ± 24.98 | 15.70 ± 35.05 | 10.81 ± 24.15 |
| 16-QAM | low | -27 | 47.80 ± 43.37 | 40.51 ± 43.44 | 46.30 ± 43.33 | 46.14 ± 42.82 |
| 16-QAM | medium | -26 | 23.40 ± 36.88 | 23.76 ± 35.71 | 22.17 ± 34.60 | 19.91 ± 30.64 |
| 16-QAM | high | -25 | 4.37 ± 8.50 | 2.09 ± 4.11 | 2.65 ± 4.95 | 2.79 ± 5.37 |
| 64-QAM | low | -22.5 | 44.98 ± 37.27 | 58.23 ± 41.47 | 44.65 ± 37.78 | 63.39 ± 40.68 |
| 64-QAM | medium | -21.5 | 32.84 ± 38.43 | 43.88 ± 32.46 | 49.85 ± 43.35 | 44.49 ± 42.96 |
| 64-QAM | high | -20.5 | 8.19 ± 8.76 | 12.40 ± 19.26 | 8.08 ± 12.61 | 19.93 ± 24.17 |

</details>

With both stages enabled, mean BLER was lower at all three selected QPSK and
16-QAM settings and higher at all three 64-QAM settings. Run-to-run variation
was large. The paired modes shared transmitted payloads and used successive
on-air windows.

See also:
[Full gain sweep](docs/neural_llr/frame_profile/bler_all_grid_gains.csv) ·
[Earlier four-mode comparison](docs/neural_llr/frame_profile/README.md#bnn-off-versus-on-at-the-strongest-settings-of-the-first-calibration-pass)

Test conditions: radio B transmitted to radio C at 906 MHz with e20 rate matching (1,280 coded bits per 640-bit block, rate 1/2), six LDPC
iterations, full band, one transmission per block and a 1:7 downlink/uplink
schedule. At each gain the four receiver modes shared a seeded payload sequence
and ran in counterbalanced order. Hardware BLER is
RX_BAD / (RX_BAD + RX_OK + RX_IDLE) and includes background traffic. Each phase
offered 200 randomized 256-byte datagrams in two seconds. The 180 selected
phases delivered 21,582 of 36,000 verified datagrams and recorded 0 RX
overruns.

See also:
[Five-run results](docs/results.csv) ·
[Scout and original-gain comparison](docs/neural_llr/frame_profile/README.md#bler-sweep-at-calibrated-gains)

In offline replay of held-out recordings in both directions, the selected model
pair made 12,231 errors in 32,105 codewords (38.10%), versus 12,818 (39.93%)
with the previous pair. On 64-QAM the selected pair measured 47.85% versus
45.29% with both stages off. These recordings cover a broader signal-to-noise
range than the on-air table.

See also: [Held-out results by capture](docs/waterfall_heldout_bler.csv)

### Release verification

The historical major-7 frame-profile firmware has SHA-256
`3baa292cb4c1228225b38ab2640e1c03276d37fef47f90af518e650a8df1107e`. Across
both clocks, the worst routed setup and hold slack were +0.097 ns and
+0.014 ns.

See also: [Timing, utilization and on-air qualification](docs/neural_llr/frame_profile/README.md#hardware-qualification)

For the earlier single-program image (`firmware/pluto_tdd_neural_llr.frm`),
Vivado 2025.2 rebuilt the design from the vendored sources and met all routed
timing constraints. The rebuilt configuration stream, from its FPGA
synchronization word onward, matched the benchtop-tested image byte for byte
(SHA-256 `dc8671628f4fc184fb4eff79b15d3bc84636c618380a3d9869bf84472c21a13b`).
The complete rebuilt firmware passed a checksummed RAM upload to a Rev.C radio.
The packaged firmware has SHA-256
`4e2a048393e2f6bdb98c8d9eaff5626271548cc2d6bdf0ca4f5c68debc14cae1`.

Training and simulation checks:

- Full training reproduced the selected plane, its metadata and the three
  decoder JSON files byte for byte.
- The neural Verilator link simulation delivered all 40 expected payload
  segments, in order, for each of QPSK, 16-QAM and 64-QAM. The classical 16-QAM
  link also delivered 40/40.
- The decoder test checked every table address for all three modulations.
- A separate end-to-end check recorded 18 fresh captures across both
  directions and all three modulations at a single TX gain. All 18 produced
  labelled codewords.
- A four-step training run selected checkpoints on validation BLER and
  evaluated them on held-out recordings.

## Getting started

1. On Linux with Python 3.10+, libiio 0.x development headers, a C compiler
   and Zig 0.13, run:
   ```sh
   python3 -m venv .venv
   .venv/bin/pip install -r requirements-radio.txt
   sh host/udp/build.sh
   sh fw/ctl/build.sh
   (cd firmware && sha256sum -c SHA256SUMS)
   ```
2. Stop the bridge on each radio, then flash and provision both radios using
   their distinct USB Ethernet addresses as `NR_IP` and `UE_IP`:
   ```sh
   for ip in "$NR_IP" "$UE_IP"; do
     .venv/bin/python host/pluto_flash.py firmware/pluto_tdd_compact_history.frm --ip "$ip"
     .venv/bin/python host/pluto_ctl.py bootstrap --ip "$ip"
     .venv/bin/python host/provision_neural.py --ip "$ip" --decoder on
   done
   ```
   Provisioning loads and verifies all three RBD1 programs. Re-run bootstrap
   and provisioning after each reboot.
3. On a suitable bench link, start these in separate shells (906 MHz,
   16-QAM, full band, comb4, one downlink and two UE uplink slots):
   ```sh
   .venv/bin/python host/udp/start_ue.py --ip "$UE_IP" --band 0xff \
       --tx-mask 0x6 --rx-mask 1 --tx-gain -12 --history on --decoder on
   ```
   ```sh
   host/udp/build/kbnn_udp --role hub --frame-profile auto --ip "$NR_IP" \
       --listen 127.0.0.1:5000 --forward 127.0.0.1:5001 \
       --freq 906000000 --tx-gain -12 --slots 3 --mod 1 --eblk 20 --iters 6 \
       --repeat 1 --band 0xff --rs 0 --history on --decoder on
   ```

Training requires a CUDA-capable Python environment with
`requirements-training.txt`. RTL simulation requires Verilator 5, Icarus
Verilog, GNU Make and a C++ compiler. Firmware rebuilds require Vivado 2025.2.

## Usage

Run these commands from the checkout root. The host and training environments
can be installed on separate machines, and the hardware tools accept radio
addresses at runtime. Set `TX_IP` and `RX_IP` to the two distinct USB Ethernet
addresses of the radios, and set `DATA` to a writable absolute path for the
dataset directory, outside the checkout.

| Task | Command | Requirements or output |
|---|---|---|
| Install radio tools | `python3 -m venv .venv && .venv/bin/pip install -r requirements-radio.txt` | Linux, Python 3.10+, libiio 0.x shared library |
| Build host bridge | `sh host/udp/build.sh` | C11 compiler and libiio. Also runs the wire and radio-quality unit tests |
| Build register service | `sh fw/ctl/build.sh` | Requires Zig 0.13 on PATH, or set `ZIG` to the executable. Produces a static ARM binary in `fw/build/` |
| Check packaged firmware | `(cd firmware && sha256sum -c SHA256SUMS)` | Complete Rev.C image plus stock FIT and lean device tree |
| Rebuild firmware | `./scripts/build_firmware.sh` | Source the Vivado 2025.2 environment first. Requires GNU Make, Python 3, Zynq-7000 part support and the C locale. Writes `build/pluto.frm`, its checksum and the routed timing report |
| Verify upload into radio RAM | `.venv/bin/python host/pluto_flash.py firmware/pluto_tdd_compact_history.frm --ip "$RX_IP" --stage-only` | Checks the transfer and deletes the temporary upload |
| Flash one radio | `.venv/bin/python host/pluto_flash.py firmware/pluto_tdd_compact_history.frm --ip "$RX_IP"` | Stop its bridge first. Uses SSH, verifies the uploaded image, flashes and reboots. Substitute `build/pluto.frm` to deploy a rebuild |
| Bootstrap both radios | `for ip in "$TX_IP" "$RX_IP"; do .venv/bin/python host/pluto_ctl.py bootstrap --ip "$ip"; done` | Starts the volatile register service; no model writes |
| Provision compact-history models | `.venv/bin/python host/provision_neural.py --ip "$RX_IP" --decoder on` | Loads and verifies all three RBD1 programs; enables neural demapping with pilot-history correction |
| Test compact model exports | `python3 -m pytest -q tests/test_rich_bytecode.py` | Verifies the frozen program format and integer parity |
| Run minimal RTL link | `make -C sim link PY="$(pwd)/.venv/bin/python"` | Verilator 5, C++ compiler, GNU Make, NumPy. Compares recovered payload bytes |
| Update a running NR radio or toggle a single neural stage | [Live AXI control commands and Python API](docs/LIVE_CONTROL.md) | Profile changes commit at a frame boundary. Each radio has independent stage enables |
| Start an automatic UE | `.venv/bin/python host/udp/start_ue.py --ip "$RX_IP" --band 0xff --tx-mask 0x6 --history on --decoder on` | The UE learns modulation, LDPC rate matching, iterations, repetitions, pilots and slot timing from NR slot 0; acquisition tuning, payload band and ownership masks remain local |
| Verify over-the-air profile inheritance | `make -C sim bootstrap_header tdd_profile PY=python3` | Tests damaged headers and decodes both peers' payloads with mismatched UE register defaults |
| Run neural RTL link | `make -C sim neural MOD=2 PY="$(pwd)/.venv/bin/python"` | Uses the compact pilot-history receiver and the matching RBD1 program. MOD 0/1/2 selects QPSK/16-QAM/64-QAM |
| Check legacy decoder RAM inputs | `make -C sim decoder PY=python3` | NumPy, h5py, Verilator 5; verifies neural, bypass and modulation-mismatch paths |
| Record a randomized four-mode training database | `PLUTO_CTL=udp .venv/bin/python host/record_training_database.py --a-ip "$TX_IP" --b-ip "$RX_IP" --data "$DATA"` | Two idle, bootstrapped radios. Alternates TX direction. Writes raw IQ, payload seeds, correction readbacks and a SHA-256 manifest. Use `--plan-only` to preview or `--max-captures N` for a resumable batch |
| Record a labelled campaign | `PLUTO_CTL=udp .venv/bin/python host/record_bler_campaign.py --a-ip "$TX_IP" --b-ip "$RX_IP" --powers=-24,-28,-32 --sessions 2 --data "$DATA"` | Alternates TX/RX. Each gain and modulation gets distinct train, validation and test seeds. Raw IQ and manifest stay in the chosen directory |
| Prepare codewords | `python nn/prepare_bler_data.py --data "$DATA" --cfo-smoothing --warmup-frames 32 --allow-unlabelled` | Run in the training environment. Verifies raw SHA-256, reconstructs labelled frames, stores caches and quality rejections |
| Train and evaluate | `python nn/train_waterfall_receiver.py "$DATA" "$OUTPUT"` | Set OUTPUT to a fresh directory. CUDA PyTorch, NumPy and h5py. Selects on validation BLER before opening test data |
| Measure five-run BLER table | `.venv/bin/python host/udp/benchmark_bler_grid.py --sender "$TX_IP" --receiver "$RX_IP" --out "$TRIAL"` | Requires two idle, bootstrapped radios on matching hardclip firmware, the UDP bridge built and a fresh output directory; select explicit legacy models on old major7 firmware for historical runs. Writes raw trials, `all_gains.csv` and `results.csv`. Use `--summarize-only` with the saved directory to regenerate the CSVs offline |
| Benchmark on air | `.venv/bin/python host/udp/benchmark_neural_llr.py --sender "$TX_IP" --receiver "$RX_IP" --plane "$MODEL/joint_plane.kbd" --model "$MODEL/mod0.json" --mix-enables --gains -32 -31 -30 --cycles 5 --out "$TRIAL"` | Both radios idle, bridge built, MODEL a model directory, TRIAL a new output directory. Saves phase counts in JSON |
| Measure three-radio 64-QAM throughput | `.venv/bin/python host/udp/benchmark_tdma64.py --nr "$NR_IP" --ue1 "$UE1_IP" --ue2 "$UE2_IP" --eblk 12 --payload 512 --loads 1.5 9 --seconds 15 --out "$TRIAL"` | Three idle radios, bridge built, fresh trial directory. Saves per-path goodput, UDP loss and FPGA counters |

The legacy capture, training and four-mode benchmarks in the table reproduce
major-7/8 experiments; use the matching firmware and model bundles. For current
compact-history bench scripts and data, see the [runtime report](docs/rich_runtime/README.md).

Capture uses the FPGA-fabric automatic gain control (AGC) by default. Pass `--fixed-rx-gain 48` for a fixed 48 dB analog receiver gain in both directions.

Use an **absolute Python executable path** or an activated virtual environment
for the simulation commands, because the Makefile changes directories. Install
the training dependencies with `python -m pip install -r requirements-training.txt`
in a CUDA-capable Python environment. To reproduce the published training mix,
pass `--initial nn/models/joint_neural_llr --historical "$HISTORY" --simulation "$SIM_DATA"`
to the trainer. `HISTORY` is a second prepared physical campaign. `SIM_DATA`
contains labelled simulation frames, block caches and a trajectory-split
capture plan with at least 64 training trajectories per modulation. New
campaigns can train on their own labelled recordings alone. The same code, data
and seed reproduce that historical model. The default trainer now chooses the exact activation from the hardclip KBD header; pass the explicit recorded legacy bundle for archival replay. Raw radio data and generated caches are
external inputs.

### Historical training capture and pilot features

The database recorder uses the measured TX gains in [results.csv](docs/results.csv)
for each modulation. Its default plan spans two directions, three modulations,
three gains and four receiver modes, with a separate randomized payload for
each train, validation and test recording (216 captures). Set `--seed` to a new
campaign seed when adding independent data. Use `--corrections off plane decoder full`
to choose modes, or `--powers=-30,-27,-24` to override the gain grid. To
resume, rerun with the same arguments and data directory. The receiver loads
the specified plane and decoder programs; their hashes are in the capture plan.

Each capture stores pre-correction I/Q samples from the ADC (analog-to-digital
converter). A separate live decode window immediately before the capture
records the applied enables, duration and RX_OK / RX_IDLE / RX_BAD counts for
that payload and gain, and the hardware counters describe that window only.
Offline extraction reconstructs codeword labels from the transmitted seed. The
**Prepare codewords** and **Train and evaluate** commands above consume this
database. Training replays the correction modes on the same underlying I/Q
samples.

The correction plane takes 26 complex pilot-derived channel estimates per
frequency group, pilot-class ages, common phase drift and a reliability feature
derived from pilot signal and residual energy. Individual complex pilot deltas
are not supplied as separate inputs. The neural soft demapper uses the signed
per-bit demapper metric, its bit position, the modulation and a two-bit
reliability bin derived from the tone weight. Pilot measurements influence the
equalized symbols and weights upstream.

See also:
[Correction plane RTL](rtl/xnor/kbnn_bnn_dec.v) ·
[Soft decoder inputs](nn/coded_inputs.py) ·
[Compiled soft decoder](nn/neural_llr.py)

### Load the historical major-8 pair

With the receiving modem idle, provision matching version8 hardclip models:

```sh
.venv/bin/python host/provision_neural.py --ip "$RX_IP"
.venv/bin/python host/pluto_ctl.py get VERSION --ip "$RX_IP"
.venv/bin/python host/pluto_ctl.py get PLANE_ACTIVATION --ip "$RX_IP"
# Expected 0x0008ffff and 0x48430421, LINK_CTRL_STATUS bit14 set. BNN_CTRL initially 0xf00.
```

For an explicitly both-on receiver, provision with `--plane on --decoder on`
while idle, then pass `--mod 0 --plane on --decoder on` to the bridge.
The independent enables and all three resident modulation programs remain
available. For older major7 tanh firmware explicitly select a matching
legacy model directory with `--models` when provisioning; cross-ABI loads
are refused. Models stay in FPGA RAM until reboot. Carrier, band and
scheduling profile must match across the link.

### Firmware inputs

The build includes the modem RTL, ROM contents, constraints, project generator
and the ADI HDL dependencies used by the Pluto project (revision
`c9a501d87a420d2e28aa9d931557bdb4122f3c4f`; license notices are in
`third_party/adi-hdl/`). Firmware assembly preserves the kernel and root
filesystem from the included ADI PlutoSDR v0.39 stock image and replaces the
FPGA payload and the Rev.C device tree. To regenerate the included device tree,
install `fdt==0.3.3` and run:

```sh
python fw/strip_pl_dt.py firmware/base/stock_v0.39.frm /tmp/revc_lean.dtb --keep dma@ --keep cf-ad9361 --keep spi@
cmp /tmp/revc_lean.dtb firmware/base/revc_lean.dtb
```

## Repository layout

| Path | Contents |
|---|---|
| `rtl/` | FPGA modem: OFDM, sync, equalizer, LDPC, BNN engine, neural soft demapper, TDD control, AXI registers |
| `sim/` | Verilator / Icarus regressions, testbenches and Python golden models |
| `vivado/` | Project generation, build and timing-closure scripts; `vivado/floorplan/` draws the floorplan figures |
| `fw/` | Firmware repacking, device tree and the ARM register-service builder |
| `firmware/` | Shipped images with checksums and the stock ADI base image |
| `host/` | Python control, capture, flashing and benchmark tools; `host/udp/` is the C bridge |
| `nn/` | Dataset preparation, model definitions, training, export and the shipped models (`nn/models/`) |
| `ldpc_tables/` | LDPC base graph tables and the Python reference encoder / decoder |
| `tests/` | Host integration checks |
| `docs/` | Figures, floorplan, live-control reference, frame-profile qualification and on-air results |
| `third_party/` | Vendored ADI HDL (`adi-hdl/`) and `iio.h`, with their own license notices |

## Reproducing the figures

```sh
python3 docs/figures/draw_modem.py           # modem_engine.png (Pycairo)
python3 docs/figures/draw_model.py           # model_fold.png
python3 docs/figures/draw_soft_demapper.py   # soft_demapper.png
python3 docs/training/plot_compact_history.py  # compact_history_training_validation.png (matplotlib)
python3 docs/training/plot_plane_history.py  # plane_training_validation.png
python3 docs/training/plot_soft_demapper_selection.py    # soft_demapper_training_validation.png
```

The floorplan figures are generated from the routed Vivado checkpoint; see
[docs/FLOORPLAN.md](docs/FLOORPLAN.md). The floorplan shown above is the
print version drawn by `reports/conference/draw_floorplan_print.py` from the
placement dump in `reports/conference/floorplan_dump/`.
`python3 reports/conference/make_figures.py` writes vector PDF versions of all
figures, without titles, for the report. The fixed-gain BLER chart is drawn by
`docs/neural_llr/frame_profile/plot_bler_fixed_gain.py` from the per-run
values in `docs/results.csv`; the benchmark's `--summarize-only` mode regenerates
`docs/results.csv`. The older five-run chart is a static SVG.

## License

First-party software is licensed under the [MIT License](LICENSE).
Third-party materials, including the vendored ADI HDL, `third_party/iio.h`,
and the ADI stock firmware components, retain their original licenses and notices.
