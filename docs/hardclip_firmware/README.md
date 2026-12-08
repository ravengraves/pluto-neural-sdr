# Hardclip multicast firmware and model ABI

This is the **default** release architecture. The signed-int8 correction
activation is implemented by comparisons, clamping and fixed shifts; the
default synthesis path does not instantiate the tanh ROM. Source-addressed
multicast and the KUD1/KUD2 TX cell-alignment capability remain in the image.
Both correction enables retain their independent interface and off-by-default
host bridge settings.

## Exact firmware and trained model

- Complete Rev.C image: `firmware/pluto_tdd_hardclip_multicast.frm`,
  12,484,240 bytes.
- SHA-256:
  `8ae4eb37114f94727714b9b2446cb646c370f78b0f24feca5ecc941c547fc2ca`.
- `VERSION = 0x0008ffff` (major8, full modem); RO register
  `PLANE_ACTIVATION` (61) reports `0x48430421`, positive signature for
  hardclip, output shift 4, modulation input shifts [1,2,0].
- Multicast `NODE_ADDRESS` register 60 retains 0x4d43 high half; the
  alignment-capability read-only bit 13 in LINK_CTRL_STATUS remains set.
  Source 0 selects ordinary KUD1; nonzero sources select KUD2.
  The bridge enables TX cell alignment via register60 write bit8.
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
`--models path/to/legacy_tanh_bundle` is the explicit older major7
option when running the matching firmware. Do not use a legacy bundle
or an unmarked experimental model on a major8 board.

The active UE launcher, BLER sweep, benchmark, capture database, trainers
and RTL replay default to the hardclip directory. The training/golden
forward explicitly selects activation from the input KBD header.
Historical low-level Network API and old image artifacts remain;
reproduce archived experiments by explicitly selecting their exact old
input bundle, script and release snapshot, not by relabeling their
results.

## Full FPGA timing and resources

Vivado 2025.2, XC7Z010CLG225-1, complete vendor project including stock
Pluto dependencies, native implementation and complete stock FIT repack.
The hardclip image met all user timing constraints on its native route,
with setup WNS +0.225 ns and hold WHS +0.011 ns, TNS/THS zero, zero
failing endpoints and pulse width slack +0.264 ns. Routed DRC summary
lists warnings but **no errors**; bit generation completed successfully.

Comparison below reads both routed checkpoints, including the **aligned
multicast tanh** comparison (its explicit fallback timing-closure
checkpoint). The two images have identical TX alignment and multicast
protocol semantics; differences include new hardclip capability/ABI
logic and normal synthesis/implementation variation. See complete reports.

| Metric | Aligned tanh | Aligned hardclip | Difference |
|---|---:|---:|---:|
| Slice LUTs | 14,687 | 14,688 | +1 |
| Slice registers | 16,551 | 16,526 | −25 |
| Occupied slices (of 4400) | 4,393 | 4,396 | +3 |
| RAMB36 | 40 | 40 | 0 |
| RAMB18 | 28 | 27 | −1 |
| BRAM tiles (of 60) | 54.0 | 53.5 | −0.5 |
| DSP48 (of 80) | 59 | 59 | 0 |
| Setup WNS (ns) | +0.022 | +0.225 | +0.203 |
| Hold WHS (ns) | +0.050 | +0.011 | −0.039 |
| Setup/hold failing endpoints | 0/0 | 0/0 | 0 |

The correction wrapper hierarchy itself uses 1830 LUT vs 1808 before,
2346 registers both, 9 RAMB36 both, 4 vs 5 RAMB18, and one DSP both.
One 18-kbit activation ROM is released. Slices remain nearly full,
so the one-BRAM saving does not imply ample additional logic capacity.
No claim of higher clock speed or energy savings without measurement.

Pre-alignment matched builds are separately archived in
`prealign/` (never deploy the pre-alignment candidate as the default):
old tanh LUT14650, FF16511, BRAM54, DSP59, WNS+.056/WHS+.008;
pre-alignment hardclip LUT14682, FF16511, BRAM53.5, DSP59,
WNS+.087/WHS+.015. The final default incorporates the additional
cell-framing alignment fix.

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
- Actual AXI emulation: major8 and hardclip signature readback,
  signature read-only; profile and independent neural transitions PASS.
- Bootstrap: 27 headers, 14 accepted, 8 rejected; slot permissions PASS.
- Final realistic three-node multicast simulation: six ordered paths
  with distinct initial DMA offsets and valid KUD2 cell CRCs; NR receives
  29 and 29 segments, UEs each receive 71 NR and 29 peer segments.
  Per-cell source/CRC/content checks report no spliced payloads.
- Release host pytest: 19 passed; C11 bridge addressed-wire/framing and
  radio-quality unit tests all passed. ARM helper compiled; native model
  loader simulator full image readback zero mismatches for matching
  legacy and hardclip, both cross-ABI combinations refused.
- Base repository host tests: 11 focused passed; legacy register daemon
  regression, including dual enable atomic update, passed.

Rebuild in a fresh isolated checkout on teto-00 (do not reuse a project
from a different source or a running multicast build):

```sh
export LC_ALL=C LANG=C LD_LIBRARY_PATH=/home/omni/code/vivado-compat
source /home/omni/code/vivado-2025.2-portable/setup.sh
bash scripts/build_firmware.sh
P=/home/omni/venvs/kbnn/bin/python
make -C sim PY="$P" plane_activation plane_wrapper bootstrap_header live_profile slot_guard decoder tdd_multicast
for m in 0 1 2; do make -C sim PY="$P" MOD="$m" neural; done
(cd build && sha256sum -c pluto.frm.sha256)
```

The final build was performed in
`/home/omni/code/pluto_hardclip_multicast_20261208`. The source corresponds
to addressed multicast feature commit 6af41d2 plus the final alignment
RTL patch and hardclip/version/RO capability changes. The exact build
input hashes are in `rtl-source.sha256`. Repacking uses the stock
v0.39 FIT and lean Rev.C DTB from the release, with SHA validation before
repack; no kernel or root filesystem reset/change beyond the normal
firmware image. Subsequent hardware results must use the exact firmware
and paired model hashes given above.
