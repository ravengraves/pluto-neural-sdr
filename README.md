# Pluto TDD neural modem

Bidirectional UDP over a time-division radio link on the ADALM-Pluto Rev.C (Zynq XC7Z010 and AD9363). The FPGA combines OFDM, QPSK/16-QAM/64-QAM, an optional I/Q correction plane, an independently switchable neural soft demapper, and LDPC. Model changes within this architecture use FPGA RAM uploads.

## Automatic NR frame profile

The current image is `firmware/pluto_tdd_frame_profile.frm` (VERSION `0x0007ffff`). The NR advertises the PHY profile, and the UE uses it for both RX and TX. The UE launcher handles control-service startup and loads the requested resident neural programs. [Usage, current FPGA utilization and on-air test results](docs/neural_llr/frame_profile/README.md)

## Three-radio TDMA throughput

**9.01 ± 1.37 Mbit/s aggregate UDP payload goodput** across five independently restarted 15-second runs, with 9 Mbit/s offered per sender. The highest of those five runs was 10.78 Mbit/s. This 64-QAM benchtop measurement counts the shared downlink once and includes both uplinks. Mean per-path UDP loss reached 82.2% under saturation. [Per-link throughput, loss and reproduction command](docs/neural_llr/frame_profile/README.md#three-radio-64-qam-throughput)

With equal 2/2/2 frame allocations and both neural receiver stages enabled, the three radios delivered **10.14 ± 1.24 Mbit/s aggregate** over five 15-second runs. Mean per-path UDP loss was 56.8–64.9% at 9 Mbit/s offered per sender. [Equal-frame BNN comparison and per-path throughput](docs/neural_llr/frame_profile/README.md#equal-transmit-allocation)

## Previous single-program image resource usage and timing

The previous single-program neural image targets the XC7Z010-1. Slack values are from routed timing analysis.

| Resource or timing metric | Used / slack | Available | Utilization |
|---|---:|---:|---:|
| Occupied slices | 4,392 | 4,400 | 99.8% |
| LUTs | 14,061 | 17,600 | 79.9% |
| Registers | 16,050 | 35,200 | 45.6% |
| 100 MHz clock WNS | +0.035 ns | | |
| Hold WHS | +0.009 ns | | |

## Benchtop results

![Mean on-air BLER by receiver mode, modulation and transmit power](docs/neural_llr/frame_profile/bler_fixed_gain_replication.svg)

Two benchtop radios approximately 2 m apart ran ten fresh trials per setting after gain selection. Bars show mean block error rate (BLER). Whiskers show one sample standard deviation across trials, clipped at zero. Each power panel uses its own vertical scale. At low power, switching both neural stages on changed mean BLER from 6.11% to 1.38% for QPSK, from 10.46% to 6.60% for 16-QAM, and from 14.22% to 25.62% for 64-QAM. [Vector PDF](docs/neural_llr/frame_profile/bler_fixed_gain_replication.pdf) · [All runs (CSV)](docs/results.csv) · [Means, standard deviations and paired intervals](docs/neural_llr/frame_profile/bler_confidence.csv)

The extended campaign reached **31 fixed-gain repetitions per setting** (21 additional repetitions). At low TX power, switching both stages on changed mean BLER from 30.84% to 24.44% for QPSK, from 32.78% to 28.14% for 16-QAM, and from 36.70% to 53.18% for 64-QAM. [Updated mean BLER, sample SD and paired intervals](docs/neural_llr/frame_profile/README.md#extended-fixed-gain-replication) · [Conference paper (PDF)](reports/conference/paper.pdf)

![On-air BLER versus measured pilot SNR for all four receiver modes](docs/neural_llr/frame_profile/bler_vs_snr.svg)

[BLER versus measured pilot SNR](docs/neural_llr/frame_profile/README.md#bler-versus-measured-pilot-snr) covers all nine TX gains per modulation. [Log-scale figure (PDF)](docs/neural_llr/frame_profile/bler_vs_snr.pdf) · [Phase measurements (CSV)](docs/neural_llr/frame_profile/bler_snr_phases.csv)

**Original five-run gain-selection sweep**

Two benchtop radios approximately 2 m apart used fixed frame profiles on firmware `0x0007ffff`. A baseline-only scout and two four-mode calibration passes showed the BLER transition shifting over time. A wider five-gain sweep then used five fresh runs at every gain and all four receiver modes. For each modulation the three increasing gains minimizing squared deviations from 50%, 30% and 10% mean both-off BLER were selected from that sweep. Selection used only the both-off results and retained every run and receiver mode at each chosen gain. These descriptive operating points were selected using the same measurements reported here. The table reports measured BLER (%) as mean ± sample standard deviation (percentage points) over five runs at each setting.

![On-air BLER by modulation, TX gain and receiver mode. The complete data table follows.](docs/neural_llr/frame_profile/bler_receiver_modes.svg)

[Download results.csv](docs/results.csv) · [Fixed-gain runs, standard deviations and paired intervals](docs/neural_llr/frame_profile/README.md#fixed-gain-replication)

<details>
<summary>View the numerical table</summary>

| Modulation | Power | TX gain (dB) | Both off | Decoder only | Plane only | Both on |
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

With both stages enabled, mean BLER was lower at all three selected QPSK and 16-QAM settings and higher at all three 64-QAM settings. Run-to-run variation was large. The paired modes shared transmitted payloads and used successive on-air windows. [Full gain sweep](docs/neural_llr/frame_profile/bler_all_grid_gains.csv) · [Earlier four-mode comparison](docs/neural_llr/frame_profile/README.md#bnn-off-versus-on-at-the-strongest-settings-of-the-first-calibration-pass)

B transmitted to C at 906 MHz with e20, six LDPC iterations, full band, one transmission per block and a 1:7 downlink/uplink schedule. At each gain the four receiver modes shared a seeded payload sequence and ran in counterbalanced order. Hardware BLER counts RX_BAD / (RX_BAD + RX_OK + RX_IDLE), including background traffic. Each phase offered 200 randomized 256-byte datagrams in two seconds. The 180 selected phases delivered 21,582/36,000 verified datagrams and recorded 0 RX overruns. [Five-run results](docs/results.csv) · [Scout and original-gain comparison](docs/neural_llr/frame_profile/README.md#bler-sweep-at-calibrated-gains)

In bidirectional held-out replay, the selected model pair made 12,231 errors in 32,105 codewords (38.10%), versus 12,818 (39.93%) with the previous pair. On 64-QAM the selected pair measured 47.85% versus 45.29% with both stages off. These recordings cover a broader signal-to-noise range than the on-air table. [Held-out results by capture](docs/waterfall_heldout_bler.csv)

## Release verification

The current frame-profile firmware has SHA-256 `3baa292cb4c1228225b38ab2640e1c03276d37fef47f90af518e650a8df1107e`. Routed setup and hold slack were +0.097 ns and +0.014 ns. [Timing, utilization and on-air qualification](docs/neural_llr/frame_profile/README.md#hardware-qualification)

For the earlier single-program image, Vivado 2025.2 rebuilt the design from the vendored sources and met all routed timing constraints. The configuration stream from its FPGA synchronization word onward matched the benchtop-tested image byte-for-byte (SHA-256 `dc8671628f4fc184fb4eff79b15d3bc84636c618380a3d9869bf84472c21a13b`). The complete rebuilt firmware passed a checksummed RAM upload to a Rev.C radio. The packaged firmware SHA-256 is `4e2a048393e2f6bdb98c8d9eaff5626271548cc2d6bdf0ca4f5c68debc14cae1`.

Full training reproduced the selected plane, its metadata, and the three decoder JSON files byte-for-byte. The neural Verilator link delivered all 40 expected payload segments in order for each of QPSK, 16-QAM and 64-QAM. The classical 16-QAM link also delivered 40/40. The decoder test checked every table address for all three modulations. A separate end-to-end check recorded 18 fresh captures across both directions and all three modulations at a single TX gain. All 18 produced labelled codewords. A four-step training run selected checkpoints on validation BLER and evaluated them on held-out recordings. The five-run table above uses the full-campaign model.

## Usage

Run these commands from the checkout root. The host and training environments can be installed on separate machines. Hardware tools accept radio addresses at runtime. Set `TX_IP` and `RX_IP` to the two distinct USB Ethernet addresses and `DATA` to a writable absolute dataset directory outside the checkout.

| Task | Command | Requirements or output |
|---|---|---|
| Install radio tools | `python3 -m venv .venv && .venv/bin/pip install -r requirements-radio.txt` | Linux, Python 3.10+, libiio 0.x shared library |
| Build host bridge | `sh host/udp/build.sh` | C11 compiler, libiio. Runs wire and radio-quality unit tests |
| Build register service | `sh fw/ctl/build.sh` | Zig 0.13 on PATH, or set `ZIG` to the executable. Produces a static ARM binary in `fw/build/` |
| Check packaged firmware | `(cd firmware && sha256sum -c SHA256SUMS)` | Complete Rev.C image plus stock FIT and lean device tree |
| Rebuild firmware | `./scripts/build_firmware.sh` | Source the Vivado 2025.2 environment first. Requires GNU Make, Python 3, Zynq-7000 part support and C locale. Writes `build/pluto.frm`, checksum and routed timing report |
| Verify upload into radio RAM | `.venv/bin/python host/pluto_flash.py firmware/pluto_tdd_frame_profile.frm --ip "$RX_IP" --stage-only` | Checks the transfer and deletes the temporary upload |
| Flash one radio | `.venv/bin/python host/pluto_flash.py firmware/pluto_tdd_frame_profile.frm --ip "$RX_IP"` | Stop its bridge first. Uses SSH, verifies the uploaded image, flashes and reboots. Substitute `build/pluto.frm` to deploy a rebuild |
| Bootstrap both radios | `for ip in "$TX_IP" "$RX_IP"; do .venv/bin/python host/pluto_ctl.py bootstrap --ip "$ip"; done` | Starts the volatile register service; repeat after reboot |
| Run minimal RTL link | `make -C sim link PY="$(pwd)/.venv/bin/python"` | Verilator 5, C++ compiler, GNU Make, NumPy. Compares recovered payload bytes |
| Update a running NR or toggle an individual neural stage | [Live AXI control commands and Python API](docs/LIVE_CONTROL.md) | Frame-boundary profile commit and independent per-radio enables |
| Start an automatic UE | `.venv/bin/python host/udp/start_ue.py --ip "$RX_IP" --tx-mask 0x6 --plane on --decoder on` | UE learns modulation, LDPC rate matching, iterations, repetitions, band, pilots and slot timing from NR slot 0 |
| Verify over-the-air profile inheritance | `make -C sim bootstrap_header tdd_profile PY=python3` | Tests damaged headers and decodes both peers' payloads with mismatched UE register defaults |
| Run neural RTL link | `make -C sim neural MOD=2 PY="$(pwd)/.venv/bin/python"` | Uses the selected plane and matching soft decoder. MOD 0/1/2 selects QPSK/16-QAM/64-QAM |
| Check every decoder RAM input | `make -C sim decoder PY=python3` | NumPy, h5py, Verilator 5; verifies neural, bypass and modulation-mismatch paths |
| Record a randomized four-mode training database | `PLUTO_CTL=udp .venv/bin/python host/record_training_database.py --a-ip "$TX_IP" --b-ip "$RX_IP" --data "$DATA"` | Two idle, bootstrapped radios. Alternates TX direction. Writes raw IQ, payload seeds, correction readbacks and a SHA-256 manifest. Use --plan-only to preview or --max-captures N for a resumable batch |
| Record a labelled campaign | `PLUTO_CTL=udp .venv/bin/python host/record_bler_campaign.py --a-ip "$TX_IP" --b-ip "$RX_IP" --powers=-24,-28,-32 --sessions 2 --data "$DATA"` | Alternates TX/RX. Each gain and modulation gets distinct train, validation and test seeds. Raw IQ and manifest stay in the chosen directory |
| Prepare codewords | `python nn/prepare_bler_data.py --data "$DATA" --cfo-smoothing --warmup-frames 32 --allow-unlabelled` | Training environment. Verifies raw SHA-256, reconstructs labelled frames, stores caches and quality rejections |
| Train and evaluate | `python nn/train_waterfall_receiver.py "$DATA" "$OUTPUT"` | Set OUTPUT to a fresh directory. CUDA PyTorch, NumPy and h5py. Selects on validation BLER before opening test data |
| Reproduce the five-run BLER table | `.venv/bin/python host/udp/benchmark_bler_grid.py --sender "$TX_IP" --receiver "$RX_IP" --out "$TRIAL"` | Two idle, bootstrapped radios on the frame-profile image, UDP bridge built, fresh output directory. Writes raw trials, all_gains.csv and results.csv. Use --summarize-only with the saved directory to regenerate the CSVs offline |
| Benchmark on air | `.venv/bin/python host/udp/benchmark_neural_llr.py --sender "$TX_IP" --receiver "$RX_IP" --plane "$MODEL/joint_plane.kbd" --model "$MODEL/mod0.json" --mix-enables --gains -32 -31 -30 --cycles 5 --out "$TRIAL"` | Both radios idle, bridge built, MODEL a model directory, TRIAL a new output directory. Saves phase counts in JSON |
| Measure three-radio 64-QAM throughput | `.venv/bin/python host/udp/benchmark_tdma64.py --nr "$NR_IP" --ue1 "$UE1_IP" --ue2 "$UE2_IP" --eblk 12 --payload 512 --loads 1.5 9 --seconds 15 --out "$TRIAL"` | Three idle radios, bridge built, fresh trial directory. Saves per-path goodput, UDP loss and FPGA counters |

Capture uses fabric AGC by default. Pass `--fixed-rx-gain 48` for a fixed 48 dB analog receiver gain in both directions.

Use an **absolute Python executable** or an activated virtual environment for the simulation commands (the Makefile changes directories). Install training dependencies with `python -m pip install -r requirements-training.txt` in a CUDA-capable Python environment. For the published training mix, pass `--initial nn/models/joint_neural_llr --historical "$HISTORY" --simulation "$SIM_DATA"` to the trainer. HISTORY is a second prepared physical campaign; SIM_DATA contains labelled simulation frames, block caches and a trajectory-split capture plan with at least 64 training trajectories per modulation. New campaigns can train using their own labelled recordings alone. Use the same code, data and seed to reproduce the shipped model. Raw radio data and generated caches are external inputs.

### Training capture and pilot features

The database recorder uses the measured TX gains in [results.csv](docs/results.csv) for each modulation. Its default plan spans two directions, three modulations, three gains and four receiver modes, with a separate randomized payload for each train, validation and test recording (216 captures). Set `--seed` to a new campaign seed when adding independent data. Use `--corrections off plane decoder full` to choose modes or `--powers=-30,-27,-24` to override the gain grid. Use the same arguments and data directory to resume. The receiver loads the specified plane and decoder programs; their hashes are in the capture plan.

Each capture stores pre-correction ADC IQ. A separate immediately preceding live decode window records the applied enables, duration and RX_OK/RX_IDLE/RX_BAD counts for that payload and gain. Hardware counters describe that window. Offline extraction reconstructs codeword labels from the transmitted seed. The **Prepare codewords** and **Train and evaluate** commands above consume this database. Training replays correction modes on the same underlying IQ.

The correction plane takes 26 complex pilot-derived channel estimates per frequency group, pilot-class ages, common phase drift and a reliability feature derived from pilot signal and residual energy. Individual complex pilot deltas are not supplied as separate inputs. The neural soft decoder uses the signed per-bit demapper metric, its bit position, the modulation, and a two-bit reliability bin derived from the tone weight. Pilot measurements influence the equalized symbols and weights upstream. [Correction plane RTL](rtl/xnor/kbnn_bnn_dec.v) · [Soft decoder inputs](nn/coded_inputs.py) · [Compiled soft decoder](nn/neural_llr.py)

### Load the selected pair

The earlier single-program image exposes VERSION `0x0007ff1f`. The current frame-profile image supports the same manual programming interface and three resident programs. With the receiving modem idle, select the program for its RX modulation. Use the factory SSH account or set `PLUTO_PASSWORD` to the radio's configured password.

```sh
export PLUTO_IP="$RX_IP"
MODEL=nn/models/bidirectional_waterfall
.venv/bin/python host/pluto_ctl.py get VERSION
.venv/bin/python host/pluto_ctl.py swap "$MODEL/joint_plane.kbd" --verify --rows 0
.venv/bin/python host/load_neural_llr.py "$MODEL/mod0.json" --ip "$RX_IP"
.venv/bin/python host/pluto_ctl.py set BNN_CTRL 0xf05
```

Pass `--mod 0 --plane on --decoder on` to the receiver bridge for QPSK. For another modulation use its matching decoder JSON and `--mod` value. Model programs live in FPGA RAM until reboot. Set both bridges to the same carrier, band and scheduling profile. The benchmark command configures these consistently and verifies payload delivery.

### Firmware inputs

The build includes the modem RTL, ROM contents, constraints, project generator, and the ADI HDL dependencies used by the Pluto project (revision `c9a501d87a420d2e28aa9d931557bdb4122f3c4f`, license notices in `third_party/adi-hdl/`). Firmware assembly preserves the kernel and root filesystem from the included ADI PlutoSDR v0.39 stock image. It replaces the FPGA payload and Rev.C device tree. To regenerate the included tree, install `fdt==0.3.3` and run:

```sh
python fw/strip_pl_dt.py firmware/base/stock_v0.39.frm /tmp/revc_lean.dtb --keep dma@ --keep cf-ad9361 --keep spi@
cmp /tmp/revc_lean.dtb firmware/base/revc_lean.dtb
```
