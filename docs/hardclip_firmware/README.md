# Hardclip multicast firmware and model ABI

This is the **default** release architecture. The signed-int8 correction
activation is implemented by comparisons, clamping and fixed shifts; the
default synthesis path does not instantiate the tanh ROM. Source-addressed
multicast and the KUD1/KUD2 TX cell-alignment capability remain in the image.
Both correction enables retain their independent interface and off-by-default
host bridge settings.

## Exact firmware and trained model

- Complete Rev.C image: `firmware/pluto_tdd_hardclip_multicast.frm`,
  12,528,396 bytes.
- SHA-256:
  `cb65b613254eb84fd7f1d3c564a6ffc1c6d154457db9101772bc5d7a71c98b87`.
- `VERSION = 0x0008ffff` (major8, full modem); RO register
  `PLANE_ACTIVATION` (61) reports `0x48430421`, positive signature for
  hardclip, output shift 4, modulation input shifts [1,2,0].
- Multicast `NODE_ADDRESS` register 60 retains 0x4d43 high half; the
  alignment-capability read-only bit 13 in LINK_CTRL_STATUS remains set.
  Source 0 selects ordinary KUD1; nonzero sources select KUD2.
  The bridge enables TX cell alignment via register60 write bit8. LINK_CTRL_STATUS bit14 positively identifies the session-stable RX telemetry fix.
- Default matching directory: `nn/models/hardclip_multicast`.
  Its KBD header requires major8 with feature specification 4.
  The three soft program JSON files include the corresponding activation
  ABI marker. Numeric plane WRAM/AUX and compiled signed6 soft LUT
  contents match the selected validation-tuned experimental candidate;
  only ABI and metadata were changed when creating the deployable bundle.

| Artifact | SHA-256 |
|---|---|
| joint_plane.kbd | fcc7947db9bb5f6f2d17a8f05f4e66c69f2279275a0c4287e36e6743baee9680 |
| mod0.json | 1ab6a28f31104a1b647023f6b432e65709e0d1a0d145813044940da8ab1fabce |
| mod1.json | 2ee450aba056938c1b6e792a614824adfdc155d363173c95b44051580a333b5d |
| mod2.json | 67ca8a810f786fccb1f4b6314bf43b16c0e593705c950182214c21f63c4ebfbd |

The prior experimental candidate was selected on new physical train/val
captures only; the already observed test split was not reopened. Its
primary full-validation both-enabled errors were 2072/8448 QPSK,
5344/17664 16-QAM, 6957/26112 64-QAM, vs the frozen tanh model's
2076/8448, 5464/17664 and 7082/26112. The 64-QAM soft program remains
the exact conventional signed6-clipped identity. These are **offline
validation counts, not new on-air BLER measurements**.

## Activation arithmetic and compatibility

The binary correction trunk and programmable plane affine A/B are unchanged
in structure. The 33-bit signed accumulator forms
`dot*A + 64*B`, shifts arithmetically by 12 and saturates to y=-512..511.
The hardclip stage, indexed by y+512, forms:

```
s := (1,2,0)[modulation]
q := clip(y << s, -128, 127)    # registered signed8
Δ := sign_extend16(q) << 4      # signed16 Q2.13 correction
```

The output stays signed16; replay saturating-adds it to I/Q exactly as
before. Only the activation itself is ROM/multiplier free; the preceding
affine multiplication remains. The soft demapper continues to consume
signed8 baseline metrics and output signed6 LLRs; the existing LDPC
contract is unchanged. The separate host reliability MLP is unaffected.

Hardclip and old tanh KBDs share the binary topology/feature specification
and RAM geometry but **not the activation ABI**. Major7 firmware and model
headers are retained for historical replay and rollback. The aligned tanh rollback
firmware SHA-256 is `b6b7b76a1467f7635c0b585fe5a33c584edfde44c4584c6913c8543d37abb651`
(`firmware/pluto_tdd_multicast.frm`). The new Python
KBD compatibility check and the ARM register helper both reject
cross-major loads; major8 also requires the exact RO activation signature.
The old C major-version comparison was corrected. The soft program loader
refuses a mismatching plane ABI marker. Use the new tools for major8;
direct experimental raw register writes are intentionally low-level and
not a safe model loader.

After stopping bridges and flashing the matching image, provision each
idle radio:

```sh
(cd firmware && sha256sum -c SHA256SUMS)
(cd nn/models/hardclip_multicast && sha256sum -c SHA256SUMS)
sh host/udp/build.sh
sh fw/ctl/build.sh
.venv/bin/python host/provision_neural.py --ip "$RADIO_IP"
```

The preflight checks all manifest hashes before model writes, loads and
checks the full joint plane (all WRAM rows and all AUX words), uploads
and verifies all 1024 soft rows per modulation, then leaves BNN_CTRL at
0xf00 by default (both stages disabled, resident multi-head tag). Explicit
`--plane on` and/or `--decoder on` activate the corresponding verified
program while still idle, for a bridge configured to start enabled.
The provisioner separately compares exact canonical A_BASE/W_BASE selector
words. After a live plane-enabled run, reload the canonical bundle before
read-only verification because those selectors are intentionally rewritten
by the sequencer; `--verify-only` does not mutate the board.
`--models path/to/legacy_tanh_bundle` is the explicit older major7
option when running the matching firmware. Do not use a legacy bundle
or an unmarked experimental model on a major8 board.

The active UE launcher, BLER sweep, benchmark, capture database, trainers
and RTL replay default to the hardclip directory. The training/golden
forward explicitly selects activation from the input KBD header.
Historical low-level Network API and old image artifacts remain;
the new header-aware tuner reproduced prior QPSK incumbent-start and
64-QAM identity-start curves, selections, exported KBD/program and logs
byte-for-byte with the explicit archival `--initial` path in a fresh
teto validation-only run. No previously held-out test data reopened.
reproduce archived experiments by explicitly selecting their exact old
input bundle, script and release snapshot, not by relabeling their
results.

## Full FPGA timing and resources

Vivado 2025.2, XC7Z010CLG225-1, complete vendor project including stock
Pluto dependencies, native implementation and complete stock FIT repack.
The hardclip image met all user timing constraints on its native route,
with setup WNS +0.275 ns and hold WHS +0.014 ns, TNS/THS zero, zero
failing endpoints and pulse width slack +0.264 ns. Routed DRC summary
lists warnings but **no errors**; bit generation completed successfully.

Comparison below reads both routed checkpoints, including the **aligned
multicast tanh** comparison (its explicit fallback timing-closure
checkpoint). The two images have identical TX alignment and multicast
protocol semantics; differences include the new hardclip capability/ABI, corrected counter and energy-classification logic and normal synthesis/implementation variation. See complete reports.

| Metric | Aligned tanh | Aligned hardclip | Difference |
|---|---:|---:|---:|
| Slice LUTs | 14,687 | 14,708 | +21 |
| Slice registers | 16,551 | 16,527 | −24 |
| Occupied slices (of 4400) | 4,393 | 4,390 | −3 |
| RAMB36 | 40 | 40 | 0 |
| RAMB18 | 28 | 27 | −1 |
| BRAM tiles (of 60) | 54.0 | 53.5 | −0.5 |
| DSP48 (of 80) | 59 | 59 | 0 |
| Setup WNS (ns) | +0.022 | +0.275 | +0.253 |
| Hold WHS (ns) | +0.050 | +0.014 | −0.036 |
| Setup/hold failing endpoints | 0/0 | 0/0 | 0 |

The correction wrapper hierarchy itself uses 1832 LUT vs 1808 before,
2346 registers both, 9 RAMB36 both, 4 vs 5 RAMB18, and one DSP both.
The routed activation hierarchy itself has 34 cells, **0 RAMB, 0 DSP** (see the cell report). One 18-kbit activation ROM is released. Slices remain nearly full,
so the one-BRAM saving does not imply ample additional logic capacity.
No claim of higher clock speed or energy savings without measurement.

Pre-alignment matched builds are separately archived in
`prealign/` (never deploy the pre-alignment candidate as the default):
old tanh LUT14650, FF16511, BRAM54, DSP59, WNS+.056/WHS+.008;
pre-alignment hardclip LUT14682, FF16511, BRAM53.5, DSP59,
WNS+.087/WHS+.015. The final default incorporates the additional
cell-framing alignment fix.

The earlier aligned hardclip build (pre counter/energy fixes) was qualified
and provisioned idle on A; retained rollback
`firmware/pluto_tdd_hardclip_multicast_pre_counter_fix.frm` SHA-256
`8ae4eb37114f94727714b9b2446cb646c370f78b0f24feca5ecc941c547fc2ca`,
WNS +.225/WHS +.011, LUT14688, FF16526, slices4396, BRAM53.5,
DSP59. Its matched comparison with aligned tanh isolates the activation
change before the receiver audit. Intermediate counter-only image
SHA `d72a94b4b38fa833abd89e96c0d84d9cd54788416cae07c0899ebb0e9cd3e51c`
was timing-qualified (+.108/+.020) but retains the energy classification
defect; archived on teto in pre_energy, **not a release default**.

## Receiver telemetry and energy-classification correction

Older firmware reset RX_OK, RX_BAD and RX_IDLE when the bootstrap receiver
reattached to a changed profile. A window crossing that event could show a
backwards step, which looks like a huge uint32 wrap when naively subtracted.
The new deframer splits session reset from profile flush: both still discard
partial decoder work, but only session reset (MODE=0 or hard receiver reset)
clears the three completed-block counters. LINK_CTRL_STATUS bit14 advertises
this behavior.

The independent firmware audit also found that the decoder's input-buffer
energy flag could be overwritten when that buffer was reused before CRC
classification. A one-bit register now retains the loaded block's own energy
flag until CRC compare. An actual-LDPC regression with two perfect blocks
followed by one zero-energy block failed prior RTL (1 good, 2 bad, 78 emitted
bytes) and passes corrected RTL (2 good, 1 bad, 156 ordered bytes). The AXI
regression seeds three nonzero uint32 counters, forces profile
reacquisition with a pending CRC, verifies counters preserved and pending
work discarded, verifies increment on the next completed bad block, then
checks they clear on MODE=0. Neither fix changes the trained model or
activation arithmetic. Old physical BLER windows remain historical; discard
invalid reset-looking deltas rather than wrapping them into errors.
The benchmark and capture helpers now reject such backwards deltas.

## Verification and reproducibility

Tests executed on teto-00 inside Omni (training Python absolute path):

- Exhaustive Verilator activation comparisons: **11,264 outputs PASS**
  (all addresses for 8 variants plus 3 modulation shifts).
- Direct complete correction wrapper with the major8 paired plane:
  **4,820 checks, four symbols per modulation, PASS** for all three.
  This tests signed I/Q output, saturating replay, features and raw dots,
  not just the isolated activation.
- Full neural end-to-end links: 40/40 expected payload segments for each
  of QPSK, 16-QAM, 64-QAM with matched plane + decoder.
- Compiled signed6 demapper RTL: 3,072 tones per modulation (neural,
  bypass, mismatched modulation paths) and 4,096 interleaved resident
  tones PASS.
- Actual LDPC energy regression: two perfect + one zero-energy input -> 2 good / 1 bad and 156 ordered bytes; session counter red/green test passed.
- Actual AXI emulation: major8 and hardclip signature readback,
  signature read-only; profile and independent neural transitions PASS.
- Bootstrap: 27 headers, 14 accepted, 8 rejected; slot permissions PASS.
- Final realistic three-node multicast simulation: six ordered paths
  with distinct initial DMA offsets and valid KUD2 cell CRCs; NR receives
  29 and 29 segments, UEs each receive 71 NR and 29 peer segments.
  Per-cell source/CRC/content checks report no spliced payloads.
- Release host pytest: 20 passed; C11 bridge addressed-wire/framing and
  radio-quality unit tests all passed. ARM helper compiled; native model
  loader simulator full image readback zero mismatches for matching
  legacy and hardclip, both cross-ABI combinations refused.
- Base repository host tests: 12 focused passed; legacy register daemon
  regression, including dual enable atomic update, passed.

Rebuild in a fresh isolated checkout on teto-00 (do not reuse a project
from a different source or a running multicast build):

```sh
export LC_ALL=C LANG=C LD_LIBRARY_PATH=/home/omni/code/vivado-compat
source /home/omni/code/vivado-2025.2-portable/setup.sh
bash scripts/build_firmware.sh
P=/home/omni/venvs/kbnn/bin/python
make -C sim PY="$P" deframer_energy plane_activation plane_wrapper bootstrap_header live_profile slot_guard decoder cell_align tdd_multicast
for m in 0 1 2; do make -C sim PY="$P" MOD="$m" neural; done
(cd build && sha256sum -c pluto.frm.sha256)
```

The final build was performed in
`/home/omni/code/pluto_hardclip_counter_20261208`. The source corresponds
to frozen audited RTL commit `71c4f8a795b42e17fedb65569becd58600069bdc`,
on the aligned multicast branch. The original hardclip activation and
the session-counter and retained-energy fixes are all included. The exact build
input hashes are in `rtl-source.sha256`. Repacking uses the stock
v0.39 FIT and lean Rev.C DTB from the release, with SHA validation before
repack; no kernel or root filesystem reset/change beyond the normal
firmware image. Subsequent hardware results must use the exact firmware
and paired model hashes given above.

## Physical boot, provisioning and three-radio multicast regression

On 8 December 2026, the final `cb65b613…` image was uploaded with a
matching local/remote MD5 and flashed on A (192.168.2.1), B (192.168.3.1)
and C (192.168.4.1). All three returned major8, the exact hardclip signature,
KUD2 capability and the session-counter capability. The checked bundle
provisioned with no word mismatches; a separate idle read-only verification
confirmed all 8,984 plane words, the two canonical runtime selector words and
all 3,072 soft-demapper rows for each radio. The flash, provisioning and
readback logs are retained in [bench/](bench/).

The five-phase direct multicast regression used B as lead, C as UE1 and A
as UE2, with both neural stages disabled. Every radio offered 20 independent
128-byte UDP datagrams per phase at 60 ms intervals, followed by a 3-second
drain. RF/coding: 906 MHz, QPSK e20, band 0x18, six LDPC iterations, R1,
−18 dB TX settings at all devices. Each measurement lasted about 4.21 s.

| Phase | Lead → UE1 | Lead → UE2 | UE1 → lead | UE2 → lead | UE1 → UE2 | UE2 → UE1 |
|---|---:|---:|---:|---:|---:|---:|
| All slots | 18/20 | 20/20 | 20/20 | 20/20 | 20/20 | 20/20 |
| Swapped slots | 19/20 | 19/20 | 20/20 | 20/20 | 20/20 | 20/20 |
| UE1 lead-only mask | 20/20 | 20/20 | 20/20 | 20/20 | 20/20 | 0 (blocked) |
| UE1 broadcast-only filter | 20/20 | 20/20 | 20/20 | 20/20 | 20/20 | 0 (blocked) |
| Legacy KUD1 | 20/20 | 20/20 | 20/20 | 20/20 | 0 (blocked) | 0 (blocked) |

All five phases passed, 516/520 allowed path deliveries, zero forbidden
path deliveries, zero duplicate tagged datagrams. UE1 reported 1,180
CRC-valid filtered KUD2 cells (including idle cells). The exact
[results](bench/multicast/results.json) include per-window physical counter
snapshots, logs, mask readbacks and commands; [CSV](bench/multicast.csv)
contains directed-link counts. This is a networking regression, not a
hardclip-on neural BLER comparison. After the test all three radios returned
to MODE=0, both independent neural enables off, all model words resident
and verified without rewriting. No new neural performance claim is made
from this disabled-NN regression.
