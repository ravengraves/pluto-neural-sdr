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

On December 7, 2026, B transmitted to C on the approximately 2 m benchtop link with both radios running firmware `0x0007ffff`. Each cell gives mean hardware BLER (%) ± sample standard deviation (percentage points) across five runs. Each run exercised all four receiver modes with identical seeded payloads in counterbalanced order.

| Modulation | TX gain (dB) | Both off | Decoder only | Plane only | Both on |
|---|---:|---:|---:|---:|---:|
| QPSK | -40 | 99.573 ± 0.100 | 99.602 ± 0.042 | 99.581 ± 0.048 | 99.597 ± 0.106 |
| QPSK | -39 | 99.584 ± 0.051 | 99.584 ± 0.055 | 99.635 ± 0.091 | 99.635 ± 0.084 |
| QPSK | -38 | 99.588 ± 0.019 | 99.414 ± 0.260 | 99.584 ± 0.068 | 99.582 ± 0.098 |
| 16-QAM | -34.5 | 99.622 ± 0.050 | 99.615 ± 0.049 | 99.606 ± 0.030 | 99.634 ± 0.049 |
| 16-QAM | -33.5 | 99.612 ± 0.029 | 99.561 ± 0.032 | 99.577 ± 0.059 | 99.587 ± 0.032 |
| 16-QAM | -32 | 99.556 ± 0.116 | 99.581 ± 0.086 | 99.535 ± 0.137 | 99.589 ± 0.025 |
| 64-QAM | -29 | 99.617 ± 0.038 | 99.638 ± 0.029 | 99.621 ± 0.038 | 99.620 ± 0.033 |
| 64-QAM | -26 | 81.283 ± 24.119 | 89.674 ± 13.610 | 78.864 ± 21.021 | 91.473 ± 12.069 |
| 64-QAM | -24 | 39.494 ± 43.216 | 49.493 ± 46.637 | 40.542 ± 43.382 | 52.119 ± 48.114 |

The fixed frame profile preserved the previous test settings: 906 MHz, full band (4.68 MHz), e20, six LDPC iterations, one transmission per block and a 1:7 downlink/uplink schedule. Each two-second phase offered 200 randomized 256-byte UDP payloads. BLER is RX_BAD / (RX_OK + RX_IDLE + RX_BAD), including background traffic. The 180 phases delivered 1,755 of 36,000 offered datagrams and recorded 0 RX overruns. The RF channel was measured in separate sessions on the two images, so their difference includes changes in link conditions. [Per-run BLER, delivery and goodput](docs/results.csv)

In the original gain sweep, QPSK and 16-QAM each delivered 0/12,000 UDP datagrams. In a separate QPSK control at −18 dB, each of the four enable combinations delivered 200/200 datagrams. Across those four control phases the receiver recorded zero bad blocks in 36,136 observed blocks. The control is excluded from the five-run statistics.

In bidirectional held-out replay, the selected model pair made 12,231 errors in 32,105 codewords (38.10%), versus 12,818 (39.93%) with the previous pair. On 64-QAM the selected pair measured 47.85% versus 45.29% with both stages off. These recordings cover a broader signal-to-noise range than the on-air table. [Held-out results by capture](docs/waterfall_heldout_bler.csv)

## Release verification

Vivado 2025.2 rebuilt the design from the vendored sources and met all routed timing constraints. The configuration stream from its FPGA synchronization word onward matched the benchtop-tested image byte-for-byte (SHA-256 `dc8671628f4fc184fb4eff79b15d3bc84636c618380a3d9869bf84472c21a13b`). The complete rebuilt firmware passed a checksummed RAM upload to a Rev.C radio. The packaged firmware SHA-256 is `4e2a048393e2f6bdb98c8d9eaff5626271548cc2d6bdf0ca4f5c68debc14cae1`.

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
| Record a labelled campaign | `PLUTO_CTL=udp .venv/bin/python host/record_bler_campaign.py --a-ip "$TX_IP" --b-ip "$RX_IP" --powers=-24,-28,-32 --sessions 2 --data "$DATA"` | Alternates TX/RX. Each gain and modulation gets distinct train, validation and test seeds. Raw IQ and manifest stay in the chosen directory |
| Prepare codewords | `python nn/prepare_bler_data.py --data "$DATA" --cfo-smoothing --warmup-frames 32 --allow-unlabelled` | Training environment. Verifies raw SHA-256, reconstructs labelled frames, stores caches and quality rejections |
| Train and evaluate | `python nn/train_waterfall_receiver.py "$DATA" "$OUTPUT"` | Set OUTPUT to a fresh directory. CUDA PyTorch, NumPy and h5py. Selects on validation BLER before opening test data |
| Benchmark on air | `.venv/bin/python host/udp/benchmark_neural_llr.py --sender "$TX_IP" --receiver "$RX_IP" --plane "$MODEL/joint_plane.kbd" --model "$MODEL/mod0.json" --mix-enables --gains -40 -39 -38 --cycles 5 --out "$TRIAL"` | Both radios idle, bridge built, MODEL a model directory, TRIAL a new output directory. Saves phase counts in JSON |
| Measure three-radio 64-QAM throughput | `.venv/bin/python host/udp/benchmark_tdma64.py --nr "$NR_IP" --ue1 "$UE1_IP" --ue2 "$UE2_IP" --eblk 12 --payload 512 --loads 1.5 9 --seconds 15 --out "$TRIAL"` | Three idle radios, bridge built, fresh trial directory. Saves per-path goodput, UDP loss and FPGA counters |

Capture uses fabric AGC by default. Pass `--fixed-rx-gain 48` for a fixed 48 dB analog receiver gain in both directions.

Use an **absolute Python executable** or an activated virtual environment for the simulation commands (the Makefile changes directories). Install training dependencies with `python -m pip install -r requirements-training.txt` in a CUDA-capable Python environment. For the published training mix, pass `--initial nn/models/joint_neural_llr --historical "$HISTORY" --simulation "$SIM_DATA"` to the trainer. HISTORY is a second prepared physical campaign; SIM_DATA contains labelled simulation frames, block caches and a trajectory-split capture plan with at least 64 training trajectories per modulation. New campaigns can train using their own labelled recordings alone. Use the same code, data and seed to reproduce the shipped model. Raw radio data and generated caches are external inputs.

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
