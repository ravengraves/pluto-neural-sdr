# Addressed multicast in TDD slots

Each device has an eight-bit address and a local receive slot mask. For example, three radios can use this schedule.

| Device | Source address | Transmit mask | Receive mask | Payloads heard |
|---|---|---|---|---|
| Lead | 17 | 0x1 | 0x6 | UE1 and UE2 |
| UE1 | 43 | 0x2 | 0x5 | Lead and UE2 |
| UE2 | 201 | 0x4 | 0x3 | Lead and UE1 |

Choose a unique address in 1–255 per transmitter. A device keeps its address when its slot assignment changes. Each bit in a mask selects a slot. The live scheduler requires a nonempty receive mask. Transmit masks must be disjoint across the network. Slot 0 belongs to the lead and every UE receives it for synchronization and profile control. A local TX mask of zero makes a UE receive-only.

### Start three bridges

Install the default `firmware/pluto_tdd_hardclip_multicast.frm` on each radio, then set the three IP variables to the radios' control addresses. See [hardclip firmware](hardclip_firmware/README.md) for the matching model bundle, compatibility checks and the latest direct multicast regression. The aligned tanh `firmware/pluto_tdd_multicast.frm` remains a legacy major7 control image. Build the tools and start the control service from the radio project directory.

```sh
sh fw/ctl/build.sh
sh host/udp/build.sh
for ip in "$NR_IP" "$UE1_IP" "$UE2_IP"; do
    python host/pluto_ctl.py bootstrap --ip "$ip" --images
done
```

The following example uses separate loopback ports for three radios attached to one host. Start each command in its own terminal, starting the lead last.

```sh
host/udp/build/kbnn_udp --role rover --ip "$UE1_IP" --frame-profile auto --band 0x18 \
    --tx-mask 2 --rx-mask 5 --node-address 43 --tx-group 7 --rx-format tagged \
    --listen 127.0.0.1:6100 --forward 127.0.0.1:6101 --tx-gain -18

host/udp/build/kbnn_udp --role rover --ip "$UE2_IP" --frame-profile auto --band 0x18 \
    --tx-mask 4 --rx-mask 3 --node-address 201 --tx-group 9 --rx-format tagged \
    --listen 127.0.0.1:7100 --forward 127.0.0.1:7101 --tx-gain -18

host/udp/build/kbnn_udp --role hub --ip "$NR_IP" --frame-profile auto --band 0x18 \
    --slots 3 --mod 0 --eblk 20 --iters 6 --repeat 1 \
    --tx-mask 1 --rx-mask 6 --node-address 17 --tx-group 0 --rx-format tagged \
    --listen 127.0.0.1:5100 --forward 127.0.0.1:5101 --tx-gain -18
```

To hear only the lead on UE1, run the following command while all three bridges are running. Restore `--rx-mask 5` to resume direct reception from UE2. The scheduler commits both local masks at a guard boundary. Unicast UDP clients can keep the same sockets through the change.

```sh
python host/link_control.py --ip "$UE1_IP" slots --tx-mask 2 --rx-mask 1
```

### Application datagrams and groups

Send the original application datagram to the bridge's listen port. The maximum input size is 1472 bytes. The default receive format forwards the original bytes. With `--rx-format tagged`, each forwarded datagram begins with four ASCII bytes `KUA1`, one unsigned byte for the originating device and one for the group. The remaining bytes are exactly the original payload. For example, a receiver can unpack the fields as follows.

```python
import struct

datagram, _ = sock.recvfrom(1478)
magic, source, group = struct.unpack_from("!4sBB", datagram)
if magic == b"KUA1":
    handle(source, group, datagram[6:])
```

Group 0 is broadcast and is accepted with every group subscription. Each sender can choose its outgoing group with `--tx-group`. By default a receiver accepts all groups in its selected slots. Each `--join-group N` adds a permitted group and enables filtering. A receiver configured with only `--join-group 0` accepts just broadcasts. Filtering occurs in the host after each cell's CRC check, before reassembly. It provides routing, with no confidentiality or sender authentication. A legacy KUD1 packet is reported as source 0 and group 0.

### Frame and cell formats

Word 60 (`NODE_ADDRESS`) reads as `0x4d43RRLL` on multicast firmware. LL is the configured local address. RR is the source of the last accepted PHY header and can change before an application reads it. The `status` command in `host/link_control.py` shows capability, local address and last received frame source. Set LL with the radio idle. LINK_CTRL_STATUS bit 13 advertises UDP cell alignment. Writing bit 8 of NODE_ADDRESS enables alignment of the DMA stream to complete 78-byte cells at LDPC block boundaries. The bridge enables it for both wire formats. Raw DMA users can leave it clear. A nonzero LL selects addressed transmission in automatic profile mode. Address zero selects the original frame header and KUD1 cells. The bridge chooses that original mode by default.

LINK_CTRL_STATUS bit 14 advertises session-wide RX_OK, RX_BAD and RX_IDLE
counts. The control API reports this flag as `session_counters`. Each 32-bit
counter wraps modulo 2³². A profile change or header reacquisition discards a
partial block and preserves the counts of completed blocks. AXI reset,
standby or leaving receive-capable MODE 1/2 clears the counts. Start a new
measurement baseline after any such reset. On earlier automatic-profile
firmware, reacquisition can clear the counters within a measurement window.

Addressed frame headers use five-bit signature 10111 and insert an eight-bit source address before the bootstrap CRC-8. The CRC covers the original coding/sequence fields and the address. All frames in all of the transmitter's slots carry it, including empty frames. A UE can decode another addressed UE under the lead's established profile. Only a lead frame renews that UE's profile lease. On a UE, BOOT_PROFILE and the BOOT_STATUS lease bit and refresh count describe the lead. BOOT_STATUS bits 7–1 describe the most recently accepted frame and can identify a peer UE. The receiver keeps timing and carrier-frequency estimates per peer slot in addressed mode. Slot 0 remains the UE's clock reference. The UE retains its existing shared analog gain control. Repetition has one combining buffer per receiver. When different transmitters interleave phases the receiver discards the interrupted group. Use 1x repetition for independent traffic in interleaved slots.

Addressed bridges use 78-byte KUD2 cells. The 32-bit packet sequence, length, offset and packet CRC occupy bytes 4–15 in the existing little-endian layout. Bytes 16–71 hold up to 56 payload bytes. Bytes 72 and 73 carry the source address and group, and bytes 74–77 hold the cell CRC-32 over the preceding 74 bytes. Idle cells carry the same address and group. Fragment assembly, duplicate suppression and application delivery use the address from the validated cell. An application can therefore identify a sender after out-of-order fragments or a live change in slot ownership.

### Verification

`make -C sim SIM=verilator tdd_multicast` runs three RTL radios with different oscillator offsets and reciprocal path delays. It starts each transmitter at a different DMA byte offset and checks burst overlap, timing, complete UDP cells and their CRCs on all six directed paths. `make -C sim cell_align` exercises both wire formats, reset during a prefix, downstream backpressure and raw DMA. `sh host/udp/build.sh` runs the fragmentation, source-collision, broadcast and group-filter tests. The hardware check requires three idle radios.

```sh
python host/udp/check_multicast.py --nr "$NR_IP" --ue1 "$UE1_IP" --ue2 "$UE2_IP" \
    --packets 30 --out /tmp/pluto-multicast-trial
```

The bench records sender-attributed packet counts for all six paths. It exchanges the two UE transmit slots, narrows UE1's read mask, then starts UE1 with a broadcast-only group filter. A final legacy phase checks the original untagged payloads on upgraded radios. The output directory contains commands, per-bridge logs, mask and counter snapshots, and one matrix per phase.

The historical aligned tanh Rev.C firmware is 12,449,064 bytes and has SHA-256 `b6b7b76a1467f7635c0b585fe5a33c584edfde44c4584c6913c8543d37abb651`. Vivado 2025.2 routed the design with setup slack +0.022 ns and hold slack +0.050 ns, with zero failing endpoints. The routed design uses 14,687 of 17,600 slice LUTs, 16,551 registers, 54 block RAM tiles and 59 DSPs. Rebuild the release with `scripts/build_firmware.sh` after sourcing Vivado.

In the 160 ms three-radio RTL run, the lead decoded 29 complete 78-byte segments from each UE. Each UE decoded 71 segments from the lead and 29 from the other UE. The simulation recorded 30 aligned UE bursts, zero overlapping transmit samples and zero TX underruns.

### Historical major7/tanh three-radio bench measurements

For the final major8/hardclip image, the five-phase three-radio regression is [documented here](hardclip_firmware/README.md#physical-boot-provisioning-and-three-radio-multicast-regression).

On 8 December 2026, the lead and two UEs sent independent 128-byte datagrams at 906 MHz, QPSK e20, six LDPC iterations, 1x repetition and band 0x18. Both neural stages were disabled. Each sender offered 30 packets at 60 ms intervals. Each receive window lasted 4.81 seconds, including three seconds to drain. One datagram had identical application bytes at every sender so the checker also exercised source attribution when payloads matched.

| TX gain settings (lead / UE1 / UE2) | Lead → UE1 | Lead → UE2 | UE1 → lead | UE2 → lead | UE1 → UE2 | UE2 → UE1 |
|---|---:|---:|---:|---:|---:|---:|
| −18 / −18 / −18 dB | 29/30 | 26/30 | 30/30 | 30/30 | 30/30 | 30/30 |
| −18 / −30 / −18 dB | 30/30 | 29/30 | 18/30 | 30/30 | 29/30 | 30/30 |

The table reports the initial all-slots phase of each independently started trial. With equal transmit settings, both direct UE paths again delivered 30/30 after their owners exchanged slots. Restricting UE1 to slot 0 yielded 29/30 lead packets and zero peer packets. Restoring UE1's peer slot and enabling its broadcast-only group filter yielded 30/30 lead packets and zero peer packets. The receiver counted 1,159 CRC-valid filtered cells, including idle cells. No tagged phase delivered a duplicate. The legacy check delivered 30/30 on each uplink and 30/30 and 29/30 on the two downlinks as untagged KUD1 datagrams.

The weaker UE1 transmitter still reached UE2 with the existing shared UE receive gain. Its uplink to the lead lost 12 of 30 packets with the original slot assignment and seven after the swap. This single pair of gain settings measures the sensitivity of these particular paths. Per-transmitter power is available through the existing `--tx-gain` option. The CSV contains all five phases of both trials, the actual masks, per-window application rates and receiver counter deltas. [Bench measurements](multicast_three_radio.csv)
