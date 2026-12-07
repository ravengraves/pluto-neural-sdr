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

Routed setup slack was +0.097 ns and hold slack was +0.014 ns. Full image VERSION is `0x0007ffff`. SHA-256 is `3baa292cb4c1228225b38ab2640e1c03276d37fef47f90af518e650a8df1107e`. [Firmware image](../../../firmware/pluto_tdd_frame_profile.frm)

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
