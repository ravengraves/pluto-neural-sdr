# NR-advertised coding profile

The NR announces its PHY profile in OFDM symbol 0. The UE checks the header before demapping the payload and uses the learned profile to build its own uplink frames. Modulation selects the resident soft-decoder program. The correction plane selects its matching head independently. The NR and UE maintain their own repetition group and phase because their slot allocations can differ.

| Set at the UE | Learned from the NR | Local radio defaults |
|---|---|---|
| Exact payload band, transmit/receive slot ownership masks, correction plane enable, soft decoder enable | QPSK/16-QAM/64-QAM, LDPC rate-matching length and iteration limit, repetition count, pilot pattern, slot count and guard duration | 906 MHz acquisition carrier, 7.68 MS/s, local gain control, radio IP and application UDP ports |

The 8,192-entry repeat combiner holds up to four subcarrier groups for QPSK, two for 16-QAM or one for 64-QAM. Single-transmission profiles can use all eight groups.

The modem implements the existing BG2/Z64 LDPC code. The header selects its rate matching and iteration limit. The RF carrier must already be tuned for the UE to hear the header. The UE can start before the NR, and the reference downlink is always slot 0. In a multi-UE setup, give each UE disjoint uplink ownership. [Wire format and register map](#on-air-bootstrap-profile)

## Bring-up

Run the following on the USB host from the repository root, with the control helper and UDP bridge built. Set `UE_IP` and `NR_IP` to the radio addresses. The UE launcher bootstraps its control service and preloads the shared plane and all three soft-decoder programs on live-control firmware, including when a stage starts disabled.

```sh
.venv/bin/python host/udp/start_ue.py --ip "$UE_IP" \
    --band 0x18 --tx-mask 0x6 --rx-mask 1 --plane on --decoder on
```

Start the NR bridge in a second shell. This example uses a three-slot superframe with two UE-owned uplink slots, 16-QAM, e20, six LDPC iterations and two repetitions.

```sh
.venv/bin/python host/pluto_ctl.py bootstrap --ip "$NR_IP" --images
host/udp/build/kbnn_udp --role hub --frame-profile auto --ip "$NR_IP" \
    --listen 127.0.0.1:5000 --forward 127.0.0.1:5001 \
    --slots 3 --mod 1 --eblk 20 --iters 6 --repeat 2 --band 0x18 --rs 0
```

A direct bridge launch uses the on-air profile by default on firmware with feature `0x0040`. For a legacy peer or an experiment with independently configured uplink/downlink coding, run both bridges with `--frame-profile fixed`. Hardware status register 35 holds the validated peer profile and register 36 reports validity, peer frame phase, group ID and acceptance/rejection counts. The UE bridge logs each accepted profile change used by host noise calibration.

An NR receiver has a single repetition-combining buffer. This bring-up covers one UE. When several UEs share an NR and use repetitions, schedule complete repetition groups contiguously; interleaved groups from different UEs require separate combining contexts.

## Runtime policy

The NR submits a whole profile at once. The UE accepts only headers advertising its exact
locally configured payload-band mask. The fixed symbol-zero control anchor uses the central
groups for acquisition. A mismatch revokes the UE's uplink permission until it hears a
matching header. The number and duration of slots come from the NR. The UE's local masks
determine which slots it can use. Both neural enables are per-radio AXI controls.

The Python API exposes local commit and peer acknowledgement separately. Read
`LinkControl.status()` for the last accepted peer profile, the applied neural enables
and the decoder table match. A host can continue offering UDP data throughout a change.
The carrier frequency remains a local tuning setting. [API examples and CLI usage](../../LIVE_CONTROL.md)

## RTL verification

On teto-00, the two-radio Verilator test transferred slot 2 from the UE to the NR and observed
four complete transmissions from its new owner. Both modems then swapped roles with MODE 1
held throughout. The new UE received 83 exact 78-byte downlink payload segments and the new NR
received 70 exact uplink segments. The bench requested standby in a quiet window. That sequence recorded zero overlapping transmissions, truncated
bursts and out-of-window DAC samples. A separate band-mismatch test observed zero UE TX samples
over 199,756 sample clocks before allowing reacquisition. The resident demapper replay matched the
reference on 183,882 interleaved stored radio tones and 4,096 switching and bypass cases.

### Three-radio TDMA test

With the current image and control service on all three radios, provision the NR’s resident
models and run the following on the USB host. The test starts both UEs, assigns one uplink
slot to each, sends distinct seeded traffic from all three nodes, and exchanges the two
uplink slots while all three bridges stay up.

```sh
.venv/bin/python host/udp/check_three_radio_tdma.py \
  --nr "$NR_IP" --ue1 "$UE1_IP" --ue2 "$UE2_IP" --out "$HOME/data/tdma-three"
```

In the resulting JSON, matrix rows identify receivers and columns identify senders, in
NR, UE1, UE2 order. The downlink payload is broadcast to both UEs. The two NR uplink counts
are matched by payload and counted independently.

## Hardware qualification

Two Pluto radios on the benchtop, approximately 2 m apart, used a 906 MHz carrier and −18 dB transmitter gain on each end. The same UE bridge acquired all three NR profiles. Each UDP packet contained 192 seeded random bytes. The table shows verified application delivery and the concurrent FPGA LDPC block counters.

| Modulation | Repeat | Band | Direction | UDP received / sent | Good / bad blocks | BLER |
|---|---:|---|---|---:|---:|---:|
| QPSK | 1 | 0xff | uplink | 30 / 30 | 8428 / 0 | 0.00% |
| QPSK | 1 | 0xff | downlink | 29 / 30 | 8273 / 0 | 0.00% |
| 16-QAM | 2 | 0x18 | uplink | 30 / 30 | 668 / 0 | 0.00% |
| 16-QAM | 2 | 0x18 | downlink | 30 / 30 | 660 / 0 | 0.00% |
| 64-QAM | 4 | 0x8 | uplink | 30 / 30 | 532 / 0 | 0.00% |
| 64-QAM | 4 | 0x8 | downlink | 30 / 30 | 529 / 0 | 0.00% |

With both bridges running, the active profile changed from 64-QAM/R4 to QPSK/R1. In the transition window, the original NR and UE received 71 and 74 of 75 offered UDP packets respectively. Independent enable control exercised all four plane/decoder combinations. During slot reassignment, the original NR received 68/75 packets and the original UE received 74/75. After reversing roles, those same endpoints received 27/30 and 26/30. After restoring their original roles, they received 24/30 and 29/30. These measurements qualify control changes and packet delivery. The block counters include ordinary background bridge traffic. [Per-direction counters](on_air.csv)

| FPGA resource | Used | Available | Usage |
|---|---:|---:|---:|
| Occupied slices | 4,399 | 4,400 | 99.98% |
| LUTs | 14,614 | 17,600 | 83.0% |
| Registers | 16,496 | 35,200 | 46.9% |
| Block RAM tiles | 54 | 60 | 90.0% |
| DSPs | 59 | 80 | 73.8% |

The 100 MHz processing domain has +0.318 ns setup slack and the radio sample domain has +0.097 ns. Their timing-model frequency estimates are 103.3 MHz and 61.8 MHz at this operating point.

Worst routed slack over all clocks was +0.097 ns setup (sample clock) and +0.014 ns hold (100 MHz clock). Per clock, setup / hold slack was +0.318 / +0.014 ns on the 100 MHz clock and +0.097 / +0.028 ns on the sample clock ([timing report](../../vivado_reports/timing.rpt), [utilization report](../../vivado_reports/utilization.rpt)). Full image VERSION is `0x0007ffff`. SHA-256 is `3baa292cb4c1228225b38ab2640e1c03276d37fef47f90af518e650a8df1107e`. [Firmware image](../../../firmware/pluto_tdd_frame_profile.frm)

## Three-radio measurements

The three radios used QPSK, e20, six LDPC iterations, one transmission per block and payload band `0x18`. Both UEs listened in slot 0. Counts are unique correct 128-byte UDP payloads.

| UE1 / UE2 transmit slots | UE1 → NR | UE2 → NR | NR → UE1 | NR → UE2 | Offered per sender |
|---|---:|---:|---:|---:|---:|
| 1 / 2 | 30 | 25 | 29 | 29 | 30 |
| 2 / 1 | 30 | 29 | 29 | 30 | 30 |

[Three-radio results CSV](tdma.csv)

## On-air bootstrap profile

On a full modem with VERSION capability `0x0040`, set `TDD_CFG[19]` on the NR and UE to enable on-air configuration. The NR advertises a symmetric profile derived from its MCS, band, pilot pattern, guard length and superframe period. The UE uses this profile for its receiver and uplink transmitter. Both radios still need the common carrier and sample rate. Each radio retains its slot ownership mask, RF gain, timing advance and analog calibration. The UE accepts only an exact match to its local BAND_CFG[7:0] payload mask. Both zero and 0xff select full band. A mismatched advertisement or local band change revokes the UE’s permission to transmit until a matching header arrives. The fixed symbol-zero control anchor is common to all payload bands.

| Register | Fields |
|---|---|
| 35, received profile | [1:0] modulation; [7:2] number of rate-matched 64-bit codeword fragments; [12:8] maximum LDPC iterations; [14:13] log2 repetitions; [15] pilot pattern; [23:16] active band mask; [26:24] guard symbols; [31:27] slots minus one |
| 36, received bootstrap status | [0] profile valid; [2:1] peer frame repeat phase; [6:3] peer repeat group ID; [7] peer is UE; [15:8] accepted header count; [23:16] rejected header count. Both counters wrap at 256 |

Every transmitted frame carries a 52-bit word in symbol zero. The 52 adjacent even/odd subcarrier pairs occupy FFT bins −52 through −1 and +2 through +53, independently of the payload band. Each even tone carries its normal full-amplitude Gold pilot. Its odd neighbor carries the same phasor at half amplitude for a zero and the negative phasor for a one. The receiver compares the signs along the reference pilot's stronger axis. It reads the bits in increasing signed-frequency order. The word contains five version/magic bits `10110`, one transmitter role bit, a four-bit repeat group ID, the 32-bit profile, the two-bit repeat phase and an eight-bit CRC. The CRC has polynomial `0x07`, starts at zero and transmits most significant bit first.

The UE accepts an NR header before opening the uplink. Each transmitter derives the group and phase from its own framer. A receiver that joins halfway through a repeated group waits for phase zero before combining. A missing, corrupt or out-of-order copy breaks the combining chain. A changed profile clears partial decoding and restarts the transmit pipeline. Loss of grid tracking or three superframe boundaries without a valid peer header closes the UE uplink pending a fresh header.

### Live profile and neural control

Full modems with VERSION feature `0x0080` accept a complete NR profile in one full-word AXI write. Word indices below are relative to the modem base.

| Word (byte offset) | Operation | Meaning |
|---|---|---|
| 37 (0x94) | Write | Submit the 32-bit profile in the word-35 field layout. Use a full write with all four byte enables. |
| 37 (0x94) | Read | Last accepted submission. It survives MODE changes. |
| 38 (0x98) | Read | Local committed TX profile, including the profile adopted by an automatic UE. |
| 39 (0x9c) | Read | [0] submit pending through TX flush; [3:1] last result; [4] an accepted submission exists; [6:5] configured bootstrap role (0 fixed, 1 NR, 2 UE). |
| 39 (0x9c) | Read | [8] applied plane enable; [9] applied decoder enable; [10] neural change pending; [11] plane owns the current symbol path; [12] enabled decoder has a ready matching table. |
| 40 (0xa0) | Read/write | BNN_CTRL requested enables at bits 0 (plane) and 2 (soft decoder). Preserve its modulation selector and other fields when changing a single enable. |

The last-submit codes are 0 for accepted or already submitted, 1 for an invalid profile, 2 for a different request still pending, 3 for an active mode other than bootstrap NR, and 4 for partial byte enables. A rejected request preserves both the accepted and the applied words. Submit in MODE 0 to prepare the NR before startup, or in the running NR to change it. Poll until word 39 bit 0 clears, then confirm word 38 equals the request. Changing the legacy MCS or band words while the automatic NR runs does not submit a new profile.

Coding-only changes finish the current TX burst and flush the queued symbols before resuming. Changing guard length or superframe period silences the NR across four old superframe boundaries for UE lease expiry. Already queued traffic can be lost during a transition. Repeated profiles must fit the combiner: at most four active band groups for QPSK, two for 16-QAM or one for 64-QAM.

In automatic operation, requested neural enables latch after a validated header when the preceding plane replay has drained. Before the next good header, word 39 bit 10 distinguishes a queued change. Several writes before the same boundary apply the latest request. Changing either enable in idle or fixed operation retains its immediate behavior. Loading a decoder program still requires MODE 0.

### Local slot ownership and standby

Word 57 bit 4 identifies support for atomic local slot changes. Each radio owns its own assignment. These registers do not change the peer’s permissions.

| Word (byte offset) | Operation | Meaning |
|---|---|---|
| 45, 46 (0xb4, 0xb8) | Read/write | Stage the local 32-bit TX and RX masks. They retain their direct behavior in MODE 0 and fixed operation. |
| 57 (0xe4) | Write | Submit both staged masks with a full-width write of 1 in automatic MODE 1 or 2. |
| 57 (0xe4) | Read | Bit 0 is pending. Bits 3:1 report success (0), invalid mask pair or command (1), busy (2), wrong mode (3) or partial command (4). Bit 4 identifies this interface. Bit 5 confirms the sample-side standby state with RF TX and DMA quiet. |
| 58, 59 (0xe8, 0xec) | Read | Committed TX and RX masks. Read after pending clears. |

Explicit submissions require disjoint masks and a nonzero RX mask. The NR must retain TX slot 0. The UE must retain RX slot 0 and may relinquish all TX slots. A mask can name slots beyond the current period. A running radio keeps its previous pair until the scheduler drains an armed frame and TX tail and reaches a guard boundary before the next slot’s RF lead. The staging bank is locked while the submission is pending. For a transfer between radios, remove the retiring transmitter’s ownership, verify its committed pair, then authorize the new transmitter.

In automatic MODE 1, TDD_CFG role 3 selects standby. Wait for word 57 bit 5 before assigning a new role. Standby clears TDD reference and RX/TX pipelines, mutes the DAC, stops DMA reads and writes and retains the loaded neural model banks. Entering standby during a burst can discard in-flight payload. Word 37 can prepare the next NR profile. Word 57 accepts either future role’s slot masks while in standby. Commit the role-appropriate masks, verify readback, then activate the new role through TDD_CFG. A newly activated UE still requires a fresh matching NR header before transmitting. To exchange roles, put the old NR into confirmed standby before activating the new NR.

Run `make -C pluto_tdd/sim SIM=verilator live_profile slot_guard tdd_live_air tdd_live_roles` for the AXI, scheduler and two-radio regressions. The radio tests compare decoded DMA bytes with each peer’s transmitted payload in separate windows before and after reassignment. The live profile test also counts DAC activity while the UE’s configured band differs from the NR advertisement.

The 2026-12-07 teto-00 Verilator run used two complete modem instances with independent AXI control, a delayed channel, carrier-frequency offset and additive noise. Each entry counts exact 78-byte payload matches to the corresponding sender.

| Simulated receive window | Downlink segments | Uplink segments |
|---|---:|---:|
| Before either change, QPSK, E20, one copy, band 0xff | 64 | 18 |
| After NR profile change and UE reacquisition, 16-QAM, E24, two copies, band 0x18 | 16 | 12 |
| After exchanging NR and UE roles in MODE 1, QPSK, E20, one copy, band 0xff | 83 | 70 |

During the band mismatch, the UE emitted zero nonzero DAC samples across 199,756 sample ticks. In the separate slot and role test, the new owner transmitted four bursts in reassigned slot 2 before the role exchange. Both tests recorded zero RF overlaps, TX underruns or burst-length errors. These packet counts come from distinct measurement windows and characterize reconfiguration and delivery.

## Five-run receiver benchmark

On December 7, 2026, B transmitted to C on the approximately 2 m benchtop link with both radios running firmware `0x0007ffff`. Each cell gives mean hardware BLER (%) ± sample standard deviation (percentage points) across five runs. Each run exercised all four receiver modes with identical seeded payloads in counterbalanced order.

| Modulation | TX gain (dB) | Both off | Soft demapper only | Plane only | Both on |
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

The fixed frame profile preserved the previous test settings: 906 MHz, full band (4.68 MHz), e20, six LDPC iterations, one transmission per block and a 1:7 downlink/uplink schedule. Each two-second phase offered 200 randomized 256-byte UDP payloads. BLER is RX_BAD / (RX_OK + RX_IDLE + RX_BAD), including background traffic. The 180 phases delivered 1,755 of 36,000 offered datagrams and recorded 0 RX overruns. The RF channel was measured in separate sessions on the two images, so their difference includes changes in link conditions. [Per-run BLER, pooled block counts, UDP delivery and goodput](results_0007ffff_original_gains.csv) · [Earlier firmware measurements](results_0007ff1f.csv)

In the original gain sweep, QPSK and 16-QAM each delivered 0/12,000 UDP datagrams. In a separate QPSK control at −18 dB, each of the four enable combinations delivered 200/200 datagrams. Across those four control phases the receiver recorded zero bad blocks in 36,136 observed blocks. The control is excluded from the five-run statistics.

## Three-radio 64-QAM throughput

**9.01 ± 1.37 Mbit/s aggregate UDP payload goodput** across five independently restarted 15-second runs, with 9 Mbit/s offered per sender. The highest of those five runs was 10.78 Mbit/s. At that offered load, mean per-path UDP loss reached 82.2%.

Three benchtop Plutos used automatic frame profiles on firmware `0x0007ffff` at 906 MHz, 4.68 MHz occupied bandwidth, −12 dB TX gain on all three radios, six LDPC iterations, R1, one guard symbol and both neural stages off. Slot 0 carried the NR broadcast, slot 1 the UE1 uplink and slot 2 the UE2 uplink. All three senders offered traffic concurrently. The scout varied coding length, payload size and offered load, then selected e12 with 512-byte UDP payloads and 9 Mbit/s offered per sender for confirmation. Both confirmation loads used fresh seeds and alternated order across sessions.

Rates are arithmetic means ± sample standard deviation in decimal Mbit/s. Each receiver verifies complete payload bytes and counts each packet once. Aggregate sums both uplinks plus the downlink packets delivered to **both** UEs within the measurement window. Late packets count toward delivery during a two-second drain and contribute zero to the measured rate.

| Offered per sender (Mbit/s) | NR → UE1 | NR → UE2 | NR → both (common) | UE1 → NR | UE2 → NR | Aggregate |
|---:|---:|---:|---:|---:|---:|---:|
| 1.5 | 1.06 ± 0.28 | 1.44 ± 0.01 | 1.03 ± 0.27 | 1.28 ± 0.09 | 1.20 ± 0.11 | 3.51 ± 0.43 |
| 9 | 5.00 ± 0.44 | 5.82 ± 0.07 | 4.79 ± 0.43 | 2.62 ± 0.27 | 1.60 ± 1.45 | 9.01 ± 1.37 |

| Offered per sender (Mbit/s) | NR → UE1 loss | NR → UE2 loss | UE1 → NR loss | UE2 → NR loss |
|---:|---:|---:|---:|---:|
| 1.5 | 29.1% | 4.1% | 14.4% | 20.1% |
| 9 | 44.3% | 35.2% | 70.7% | 82.2% |

UE2’s uplink fell below 0.08 Mbit/s in two of the five saturated runs. The aggregate rate includes this variation between receivers.

Run the benchmark on the USB host with three idle radios and the UDP bridge built. Set each environment variable to its board address and choose a fresh output directory.

```sh
.venv/bin/python host/udp/benchmark_tdma64.py \
  --nr "$NR_IP" --ue1 "$UE1_IP" --ue2 "$UE2_IP" \
  --tx-gain -12 --eblk 12 --payload 512 --loads 1.5 9 --runs 1 --seconds 15 \
  --out "$HOME/data/tdma64-run1"
```

Each invocation saves its commands, per-radio firmware versions, bridge logs, hardware counters and per-path results. The two-second warmup and drain are outside the timed delivery window. The archived CSV includes all 28 scouting windows and ten confirmation windows. [Per-run throughput and loss](tdma64.csv)

## Equal transmit allocation

All three senders offered traffic concurrently. Each radio transmitted 64-QAM in its assigned TDMA slots on the approximately 2 m bench. Each row reports five separately restarted 15-second runs. Each sender offered 9 Mbit/s of randomized 512-byte UDP payloads. The two receiver configurations reused the same five payload seeds and alternated test order. Both stages on enables the resident correction plane and soft decoder on every receiver. The test checked applied AXI enables and matching programs before and after each window. All configurations used firmware `0x0007ffff`, 906 MHz, full band, e12, six LDPC iterations, R1 and −12 dB TX gain.

Slot 0 carries two NR frames for synchronization, and each later slot carries one frame. For 2/2/2, the NR owns slot 0, UE1 owns slots 1–2 and UE2 owns slots 3–4. For 4/4/4, the NR owns slots 0–2, UE1 owns slots 3–6 and UE2 owns slots 7–10. Both UEs listen in all NR slots. The NR listens in both UE allocations. This gives each radio equal scheduled data frames in the two new schedules. The 2/1/1 split repeats the original measurement as a control.

Mean ± sample standard deviation of verified UDP payload goodput in Mbit/s:

| TX frames (NR/UE1/UE2) | Both neural stages | NR → UE1 | NR → UE2 | NR → both | UE1 → NR | UE2 → NR | Aggregate |
|---|---|---:|---:|---:|---:|---:|---:|
| 2/1/1 | off | 3.34 ± 1.20 | 5.83 ± 0.07 | 3.20 ± 1.16 | 2.67 ± 0.23 | 2.28 ± 0.54 | 8.15 ± 0.44 |
| 2/1/1 | on | 2.46 ± 1.72 | 5.79 ± 0.09 | 2.36 ± 1.64 | 2.69 ± 0.23 | 2.21 ± 0.63 | 7.26 ± 1.31 |
| 2/2/2 | off | 2.60 ± 0.60 | 3.75 ± 0.04 | 2.45 ± 0.56 | 3.82 ± 0.21 | 2.69 ± 1.05 | 8.95 ± 1.10 |
| 2/2/2 | on | 3.30 ± 0.53 | 3.73 ± 0.08 | 3.12 ± 0.51 | 3.87 ± 0.18 | 3.15 ± 0.88 | 10.14 ± 1.24 |
| 4/4/4 | off | 2.32 ± 1.03 | 2.73 ± 1.47 | 1.94 ± 1.13 | 2.91 ± 1.53 | 2.07 ± 1.22 | 6.92 ± 3.72 |
| 4/4/4 | on | 1.06 ± 1.32 | 1.44 ± 1.81 | 0.78 ± 1.29 | 1.48 ± 2.02 | 1.02 ± 1.56 | 3.28 ± 4.70 |

NR → both counts a payload once when both UEs received that exact packet during the window. Aggregate adds this common downlink to the two uplinks. UE uplink traffic terminates at the NR. Neither UE listens during the other UE’s slots. UDP loss below includes a two-second drain for late packets.

| TX frames | Both neural stages | NR → UE1 loss | NR → UE2 loss | UE1 → NR loss | UE2 → NR loss |
|---|---|---:|---:|---:|---:|
| 2/1/1 | off | 62.8% | 35.1% | 70.2% | 74.6% |
| 2/1/1 | on | 72.6% | 35.5% | 69.9% | 75.3% |
| 2/2/2 | off | 71.0% | 58.2% | 57.4% | 70.1% |
| 2/2/2 | on | 63.3% | 58.4% | 56.8% | 64.9% |
| 4/4/4 | off | 74.2% | 69.6% | 67.6% | 76.9% |
| 4/4/4 | on | 88.2% | 84.0% | 83.5% | 88.6% |

To reproduce one measurement, run the command below on the USB host with the models resident on three idle radios. Use `--neural off` for bypass and `--frames 4/4/4` for the longer equal allocation.

```sh
.venv/bin/python host/udp/benchmark_tdma64.py \
  --nr "$NR_IP" --ue1 "$UE1_IP" --ue2 "$UE2_IP" --frames 2/2/2 --neural on \
  --tx-gain -12 --eblk 12 --payload 512 --loads 9 --seconds 15 --runs 1 \
  --out "$HOME/data/tdma-equal-run1"
```

[All 30 runs, per-path packet counts and applied neural enables](tdma64_equal.csv)

## Repeat of the 2/2/2 comparison

Five fresh pairs used the equal two-frame allocation on firmware `0x0007ffff`. Each trial restarted all three bridges. The modes shared one new payload seed per pair and alternated order between pairs. At 906 MHz each sender offered 9 Mbit/s of 512-byte UDP payloads over 15 seconds using 64-QAM, e12, R1, six LDPC iterations, full band and −12 dB TX gain. Both stages were verified on all three receivers. The table reports mean ± sample standard deviation of verified UDP payload goodput in Mbit/s. The common downlink counts each broadcast once upon delivery to both UEs.

| Plane and decoder | NR → both UEs | UE1 → NR | UE2 → NR | Aggregate |
|---|---:|---:|---:|---:|
| Off | 3.48 ± 0.07 | 3.86 ± 0.16 | 3.01 ± 0.33 | 10.35 ± 0.31 |
| On | 3.50 ± 0.07 | 3.95 ± 0.19 | 2.75 ± 1.20 | 10.20 ± 1.32 |

Across the five pairs, the mean on-minus-off aggregate difference was -0.15 Mbit/s (sample SD 1.13). The on and off measurements occupied successive on-air windows. [Ten individual runs](tdma64_222_repeat.csv)

## BNN off versus on at the strongest settings of the first calibration pass

Over the approximately 2 m B → C link, each receiver mode ran five times at the same gain and coding profile. The table gives mean hardware BLER (%) ± sample standard deviation (percentage points). BNN on enables both the correction plane and the soft decoder. The four-mode experiment used a fixed 906 MHz profile, full band, e20, six LDPC iterations and R1.

| Modulation | TX gain (dB) | Both off | Soft demapper only | Plane only | Both on |
|---|---:|---:|---:|---:|---:|
| QPSK | -34 | 58.8 ± 37.3 | 54.3 ± 29.1 | 65.1 ± 29.9 | 62.7 ± 31.7 |
| 16-QAM | -28.75 | 42.7 ± 21.3 | 39.6 ± 36.7 | 40.5 ± 33.7 | 42.5 ± 17.6 |
| 64-QAM | -23.25 | 29.8 ± 30.8 | 47.4 ± 41.8 | 34.1 ± 39.1 | 46.4 ± 43.5 |

[All first-pass gains, individual runs and pooled counts](bler_first_calibration_pass.csv)

## BLER sweep at calibrated gains

Two benchtop radios approximately 2 m apart used fixed frame profiles on firmware `0x0007ffff`. A baseline-only scout and two four-mode calibration passes showed the BLER transition shifting over time. A wider five-gain sweep then used five fresh runs at every gain and all four receiver modes. For each modulation the three increasing gains minimizing squared deviations from 50%, 30% and 10% mean both-off BLER were selected from that sweep. Selection used only the both-off results and retained every run and receiver mode at each chosen gain. These descriptive operating points were selected using the same measurements reported here. The table reports measured BLER (%) as mean ± sample standard deviation (percentage points) over five runs at each setting.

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

B transmitted to C at 906 MHz with e20, six LDPC iterations, full band, one transmission per block and a 1:7 downlink/uplink schedule. At each gain the four receiver modes shared a seeded payload sequence and ran in counterbalanced order. Hardware BLER counts RX_BAD / (RX_BAD + RX_OK + RX_IDLE), including background traffic. Each phase offered 200 randomized 256-byte datagrams in two seconds. The 180 selected phases delivered 21,582/36,000 verified datagrams and recorded 0 RX overruns. [Five-run results](../../results.csv) · [Baseline scout counts](baseline_scout.csv) · [First four-mode calibration pass](bler_first_calibration_pass.csv) · [Second calibration pass](bler_second_calibration_pass.csv) · [All five grid gains per modulation](bler_all_grid_gains.csv) · [Original-gain sweep on this image](results_0007ffff_original_gains.csv)

Reproduce the complete five-gain measurement on two idle radios with the control service running and the UDP bridge built. Use a fresh output directory.

```sh
.venv/bin/python host/udp/benchmark_bler_grid.py \
  --sender "$TX_IP" --receiver "$RX_IP" --out "$TRIAL"
```

To regenerate both CSVs from the saved trial JSON, run the same command with `--summarize-only`.


## Fixed-gain replication

Two additional five-run batches kept all nine previously selected TX gains fixed. Each batch restarted the bridges for every repetition and modulation, used fresh payload seeds, varied gain order, and counterbalanced the four receiver modes. The two radios used firmware `0x0007ffff`, 906 MHz, full band, e20, six LDPC iterations, R1, and the same fixed 1:7 downlink/uplink profile. Each two-second phase offered 200 seeded 256-byte datagrams. Both neural stages on uses the correction plane and the soft head before LDPC.

The table below uses **only the ten new runs per condition**. Entries are mean BLER (%) ± sample SD (percentage points). The final column is the mean within-run difference between both on and both off, in percentage points. Negative values favor both on. Approximate two-sided paired Student t intervals use nine degrees of freedom. The four arms shared payload seeds and occupied successive RF windows on the same bench; variation across other hardware, locations and days is outside these intervals.

| Modulation | TX gain (dB) | Both off | Soft demapper only | Plane only | Both on | Both on − off, pp (95% CI) |
|---|---:|---:|---:|---:|---:|---:|
| QPSK | -32 | 6.11 ± 9.53 | 2.17 ± 5.51 | 2.95 ± 7.04 | 1.38 ± 2.58 | -4.73 (-10.93, +1.47) |
| QPSK | -31 | 0.13 ± 0.22 | 0.05 ± 0.14 | 0.44 ± 0.85 | 0.02 ± 0.03 | -0.12 (-0.26, +0.02) |
| QPSK | -30 | 0.01 ± 0.01 | 0.00 ± 0.00 | 0.01 ± 0.01 | 0.00 ± 0.00 | -0.01 (-0.02, +0.00) |
| 16-QAM | -27 | 10.46 ± 13.46 | 9.94 ± 13.99 | 7.51 ± 11.43 | 6.60 ± 7.29 | -3.86 (-9.19, +1.48) |
| 16-QAM | -26 | 0.48 ± 0.34 | 0.16 ± 0.13 | 0.42 ± 0.40 | 1.07 ± 2.94 | +0.58 (-1.57, +2.73) |
| 16-QAM | -25 | 0.10 ± 0.05 | 0.01 ± 0.03 | 0.09 ± 0.09 | 0.00 ± 0.01 | -0.10 (-0.12, -0.07) |
| 64-QAM | -22.5 | 14.22 ± 9.67 | 28.75 ± 18.46 | 17.41 ± 12.99 | 25.62 ± 17.19 | +11.40 (+4.25, +18.55) |
| 64-QAM | -21.5 | 1.54 ± 0.98 | 3.06 ± 2.47 | 1.65 ± 1.30 | 2.69 ± 1.90 | +1.15 (+0.33, +1.97) |
| 64-QAM | -20.5 | 0.89 ± 2.02 | 0.13 ± 0.11 | 0.26 ± 0.18 | 0.19 ± 0.14 | -0.69 (-2.18, +0.79) |

### Extended fixed-gain replication

The extended session added 21 complete repetitions per setting. The table combines these with the first ten fixed-gain repetitions (n = 31 per cell). The original five gain-selection runs are reported separately. Across 756 included two-second phases, the new session delivered 93,064 of 151,200 offered datagrams. The receiver counted 3,720,983 bad blocks among 14,076,199 observed blocks and 0 overruns. The radios were approximately 2 m apart at 906 MHz.

| Modulation | TX gain (dB) | Both off | Soft demapper only | Plane only | Both on | Both on − off, pp (95% CI) |
|---|---:|---:|---:|---:|---:|---:|
| QPSK | -32 | 30.84 ± 29.20 | 27.78 ± 32.93 | 28.33 ± 30.80 | 24.44 ± 28.21 | -6.41 (-11.95, -0.86) |
| QPSK | -31 | 5.00 ± 9.18 | 3.71 ± 8.79 | 5.05 ± 9.74 | 3.40 ± 7.29 | -1.60 (-2.85, -0.34) |
| QPSK | -30 | 0.17 ± 0.54 | 0.03 ± 0.11 | 0.21 ± 0.63 | 0.08 ± 0.34 | -0.09 (-0.17, -0.01) |
| 16-QAM | -27 | 32.78 ± 30.41 | 35.50 ± 31.86 | 34.36 ± 31.82 | 28.14 ± 28.27 | -4.64 (-10.20, +0.91) |
| 16-QAM | -26 | 11.54 ± 20.74 | 14.11 ± 27.17 | 10.41 ± 19.80 | 10.63 ± 18.66 | -0.91 (-3.64, +1.82) |
| 16-QAM | -25 | 1.95 ± 5.38 | 1.63 ± 4.51 | 2.72 ± 7.71 | 1.63 ± 4.64 | -0.32 (-1.62, +0.98) |
| 64-QAM | -22.5 | 36.70 ± 28.68 | 54.49 ± 33.73 | 39.20 ± 29.60 | 53.18 ± 33.77 | +16.48 (+10.63, +22.34) |
| 64-QAM | -21.5 | 19.64 ± 28.72 | 26.07 ± 31.85 | 19.89 ± 29.06 | 28.15 ± 32.00 | +8.51 (-1.54, +18.56) |
| 64-QAM | -20.5 | 4.26 ± 10.16 | 8.23 ± 17.93 | 4.59 ± 10.75 | 8.67 ± 18.72 | +4.41 (+0.95, +7.87) |

Entries are mean BLER (%) ± one sample standard deviation (percentage points). The final column gives the within-repetition difference and a nominal paired Student t interval with 30 degrees of freedom. Repetitions share one bench and successive RF windows, so these intervals describe within-bench variation.

In the results CSV, data rows 1–36 are the gain-selection sweep, rows 37–108 are the first ten fixed-gain repeats, and rows 109–288 are the extended fixed-gain session. Each batch has 36 rows in the same order. The `runs` column counts the populated per-run values in each row. The confidence CSV provides the original ten, the extended session alone, the combined fixed-gain repeats, and descriptive subsets including calibration. [All per-run BLER values](../../results.csv) · [Means, sample SDs and paired intervals](bler_confidence.csv)

### Merged repetitions at the nine fixed gains

The pilot-SNR sweeps below include the nine fixed gains, with the same two-second windows and shared payload seed across the four modes. Merging those repetitions with the 31 fixed-gain repetitions gives n = 52 for QPSK and n = 51 for 16-QAM and 64-QAM. `plot_bler_fixed_gain.py --write-confidence` writes these as subset `merged_51_52` in `bler_confidence.csv` and draws `bler_fixed_gain_replication.svg` from them. The channel was better during the SNR sweeps, so the merged means blend two operating points.

| Modulation | TX gain (dB) | n | Both off | Soft demapper only | Plane only | Both on | Both on − off, pp (95% CI) |
|---|---:|---:|---:|---:|---:|---:|---:|
| QPSK | −32 | 52 | 21.52 | 19.21 | 20.00 | 17.37 | −4.15 (−7.50, −0.79) |
| 16-QAM | −27 | 51 | 22.26 | 22.48 | 22.64 | 19.23 | −3.03 (−6.39, +0.32) |
| 64-QAM | −22.5 | 51 | 24.28 | 38.73 | 25.98 | 38.68 | +14.39 (+9.07, +19.71) |

## BLER versus measured pilot SNR

![Measured hardware BLER on a logarithmic axis versus effective pilot SNR for four receiver modes in QPSK, 16-QAM and 64-QAM](bler_vs_snr.svg)

Two sessions on the same approximately 2 m, 906 MHz benchtop link produced 2,196 two-second windows, with 73.2 minutes inside timed windows. Each session used nine TX gains spaced by 0.5 dB, spanning −33 to −29 dB for QPSK, −28 to −24 dB for 16-QAM, and −23.5 to −19.5 dB for 64-QAM. The four receiver modes shared a payload seed within each modulation, gain and repetition. The second session used fresh seeds. Combined phase-mean pilot SNR ranges were QPSK 1.9–12.1 dB, 16-QAM 8.2–16.6 dB, 64-QAM 11.1–21.0 dB.

| Session (UTC) | Sweep span (min) | Repetitions (QPSK / 16-QAM / 64-QAM) | Included windows | Bad / observed blocks | RX overruns |
|---|---:|---:|---:|---:|---:|
| 2026-12-08 02:08 UTC – 2026-12-08 03:07 UTC | 58.9 | 10 / 10 / 10 | 1,080 | 725,935 / 20,105,590 | 0 |
| 2026-12-08 03:13 UTC – 2026-12-08 04:12 UTC | 59.3 | 11 / 10 / 10 | 1,116 | 1,340,476 / 20,429,588 | 0 |

The plotted data cover 40,535,178 hardware blocks. The first session archive also retains its 18 windows from an interrupted sweep. The waterfall uses completed modulation sweeps from both sessions.

The host sampled the pilot registers every 100 ms during payload transmission. For each usable read, effective pilot SNR in dB is `10 log10(2 × RX_SIG / RX_NOISE − 1)`. The factor of two follows the equalizer register scaling and the subtraction removes the noise contribution to pilot power. The phase mean averages valid dB readings. The recorder retains the raw register values and skips an estimate if the block counters did not advance, the noise register changed across the signal read, or the powers yield an undefined logarithm. 43,771 of 43,920 reads were usable, and 0 windows lacked a valid SNR. This estimates effective SNR from pilot residuals, which also contain temporal channel variation and synchronization error.

The curve groups phase-mean SNR into half-open 0.5 dB bins separately for each receiver mode and modulation. Each point is drawn at the mean phase SNR of that bin. BLER pools hardware bad blocks divided by bad, good and idle blocks. An open downward triangle marks zero observed errors at the one-block resolution (1 / observed blocks). Empty bins have no connecting line. `plot_bler_snr_waterfall.py` in this directory draws the same bins with ±1 bootstrap standard error whiskers ([SVG](bler_snr_waterfall.svg), [PDF](bler_snr_waterfall.pdf)); it is the version used in the conference paper. The bin CSV gives the number of windows and blocks behind each point. [Vector PDF](bler_vs_snr.pdf) · [Plotted bins](bler_vs_snr.csv) · [Per-window SNR and BLER](bler_snr_phases.csv) · [Combined per-gain means and sample SDs](bler_snr_gains.csv) · [Session-level results](../../results.csv)

The `campaign` column in the release results CSV identifies `pilot_snr` rows. Rows 289–396 describe the first SNR session, and rows 397 onward describe the extension. Each ledger row holds up to ten repetitions. The combined per-gain file uses every repetition for its mean and sample SD. In the per-window file, runs 1–10 are the first session and run 11 onward is the extension. Earlier campaigns retain their BLER measurements and have empty SNR fields. The `mean_rx_sig` and `mean_rx_noise` columns are raw register units.

The extension used base seed 64710000. Use a fresh output directory for each acquisition. Rebuild the plot offline from the saved phase CSV with Python and Matplotlib.

```sh
.venv/bin/python host/udp/benchmark_bler_grid.py --sender "$TX_IP" --receiver "$RX_IP" --out "$TRIAL" --snr-sweep --minutes 60 --seed 43710000
python3 host/udp/plot_bler_snr.py "$TRIAL/phases.csv" --out "$TRIAL/bler_vs_snr" --bin-db 0.5
```
