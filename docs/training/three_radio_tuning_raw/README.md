# Three-radio receiver tuning, 2026-12-08

This directory records a **validation-selected** receiver refit from the new
eight-level A/B/C campaign. It is not a second on-air benchmark. The codeword
replay uses labelled physical captures and a bit-exact forward LDPC decoder
(e20, six iterations, signed integer messages); the optimizer uses STE only
in backward. Each physical split includes 48 captures per modulation, across
the six directed links and eight levels. The historical bidirectional captures
and motion/noise simulation examples contribute training data only. New and
historical payload seeds, including adjacent secondary seeds, are distinct;
the simulated trajectory train/validation/test split is preserved.

## Reproduction

Dataset roots on teto-00 inside Omni:

- `/home/omni/code/data/pluto_waterfall_abc8_live_20261208`
- `/home/omni/code/data/pluto_bidir_waterfall_20261205` (historical)
- `/home/omni/code/data/joint_mobility_v15_final/sim_budget` (simulation)

Run with `/home/omni/venvs/kbnn/bin/python`, CUDA PyTorch, and the campaign's
release snapshot on PYTHONPATH. From the repository root (the script uses
the release's adjacent nn/host/sim paths):

```sh
D=/home/omni/code/data
C="$D/pluto_waterfall_abc8_live_20261208"
P=/home/omni/venvs/kbnn/bin/python
INITIAL=nn/models/bidirectional_waterfall
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
# Use fresh directories.
RUN="$D/new_tune"
ALT="$D/new_tune_identity64"
# Train independent modulations on 4090 / 3090:
for m in 0 1 2; do
  "$P" nn/tune_waterfall_receiver.py train "$C" "$RUN" --mod "$m" --initial "$INITIAL" \
    --historical "$D/pluto_bidir_waterfall_20261205" \
    --simulation "$D/joint_mobility_v15_final/sim_budget"
done
"$P" nn/tune_waterfall_receiver.py train "$C" "$ALT" --mod 2 --initial "$INITIAL" \
  --identity-init --historical "$D/pluto_bidir_waterfall_20261205" \
  --simulation "$D/joint_mobility_v15_final/sim_budget"
"$P" nn/tune_waterfall_receiver.py seal "$C" "$RUN" --initial "$INITIAL" --alternate-mod2 "$ALT"
(cd "$RUN/frozen" && sha256sum -c SHA256SUMS)
# Only after all three candidates and SHA hashes are frozen:
for m in 0 1 2; do
  "$P" nn/tune_waterfall_receiver.py test "$C" "$RUN" --mod "$m" --initial "$INITIAL"
done
```

Set CUDA_VISIBLE_DEVICES to 0 for modulations 0 and 2 incumbent-start, 1
for modulation 1 and the 64-QAM identity branch, as recorded in experiment.json.
Use fresh directories; script refuses an existing modulation or sealed
directory. Exact executed source copies are retained alongside logs.
GPU floating gradient calculations need not be bitwise reproducible across
devices or versions; exact integer inference and selected SHA-verified
artifacts are retained.

## Curves and selection

| Modulation | New training blocks | Historical training blocks | Simulation training blocks | Full validation / test blocks each |
|---|---:|---:|---:|---:|
| QPSK | 8,448 | 4,697 | 1,408 | 8,448 |
| 16-QAM | 17,664 | 8,280 | 2,944 | 17,664 |
| 64-QAM | 26,112 | 9,690 | 4,352 | 26,112 |

A mixed optimizer batch samples 64 new and 16 historical physical blocks;
25% enable plane only, 25% LLR only, and 50% both. Eight train simulation
blocks are drawn independently; only the soft head is enabled for those.
The mixed loss weights are 0.875 physical and 0.125 simulation. The
smooth block loss is mean softplus(logsumexp(-correct-signed posterior/T)).
This unbounded surrogate is sensitive to unrecoverable blocks; the exact
decoded-block criterion is used rather than assuming the surrogate or
training BLER decreases monotonically.

The incumbent-start grid uses (head/affine LR, threshold LR, loss temperature)
(0.20, 0, 4), (0.05, 0, 4), (0.10, 0.09, 8), (0.30, 0.18, 4).
The additional 64-QAM identity-start comparison uses (0.05, 0, 4) and
(0.10, 0, 8), with no head bins held fixed. The identity starting point
is exact clipped conventional LLR, not the prior nonlinear 64-QAM head.
Temperature T=4 is the common **monitor** on both train and validation
probes even when the optimizer trains through T=8. The plotted monitor
is not the stream of instantaneous mixed-batch optimizer losses.

Each train/validation curve uses the same independently seeded fixed
12-codeword sample per capture at all checkpoints (576 words per split,
modulation, and correction mode), at real steps 0, 8, 16, 32, 48, 64,
96 and 128. Sum `errors` and `blocks` before taking BLER; sum
`loss_sum` and `blocks` before averaging the T=4 monitor.
No smoothing. Each trial's two best nonzero validation-probe checkpoints
and the last checkpoint are re-evaluated against the full validation
set. Selection minimizes exact both-enabled validation errors, then the
sum for the remaining modes, then earlier step; the unchanged incumbent
is included as a finalist. All three modulation programs are frozen
together before held-out codewords are opened.

## Results and limitations

Order of correction modes is (plane, LLR): off/off, off/on, on/off, on/on.
The chosen QPSK head/affine fit changes no BNN thresholds. The chosen
16-QAM program changes 16/20 binary thermometer cutpoints, together with
learned head and plane affine parameters. The shared plane WRAM/trunk
is unchanged. The chosen 64-QAM head, after identity initialization and
8 training steps, still implements the exact conventional clipped LLR
over all 3072 signed-byte table addresses. Its 64-QAM decoder-enabled
and decoder-disabled scores must therefore match within each plane
setting; improvement versus the old nonlinear 64-QAM head is removal of
a degrading transform, not a new nonlinear decoding gain.

| Modulation | Selected trial/step | Validation both-on old → new | Held-out both-on old → new |
|---|---|---:|---:|
| QPSK | head_lr005 / 96 | 2090 → 2076 / 8448 | 2159 → 2164 / 8448 |
| 16-QAM | binary_lr010 / 48 | 5664 → 5464 / 17664 | 5470 → 5296 / 17664 |
| 64-QAM | identity_lr005 / 8 | 9769 → 7082 / 26112 | 10004 → 7505 / 26112 |

Full held-out per-capture records are `incumbent_start/test*.json`;
aggregate counts by modulation, receiver and link are
`heldout_summary.csv`. The held-out QPSK result does not establish
improvement over incumbent. Nor does selected 64-QAM both-on beat
conventional both-off (7339/26112). This is a shared-device split,
not a receiver-identity holdout.

The frozen candidate passed exact numerical checks: all exported head
LUTs compile from rounded coefficients/thresholds with an exhaustive
address comparison, all plane affine coefficients and all four mode
forward LLRs agree on the validation probe after reloading exported
programs, and packed row sign-unpacking reproduces every table address.
See `export_parity.json`. The FPGA/radio remeasurement is separate
from these replay results.

## Reproduction and focused tests

The final canonical script (`nn/tune_waterfall_receiver.py`, SHA256
`7a29092c2e31a304c4e8a316b2f2f7f8fcb67bf8711f4b1bce22e5152858bf0f`)
was rerun independently with exactly the same data, seed and GPU for
QPSK incumbent-start and 64-QAM identity-start in the fresh directory
`/home/omni/code/data/pluto_abc8_tune_20261208_repro_check`. Both reruns
produced **byte-identical** baseline JSON, complete probe CSV, selection
JSON, log, selected plane KBD and selected program JSON. This is a
reproducibility check only; no held-out data were loaded and no frozen
candidate was changed.

A new CPU-only parity test (`tests/test_tune_receiver.py`) exercises
nontrivial learned cutpoint, affine and head updates for all three
modulations and compares all addresses against an independently
recompiled/reloaded program: **3 passed** on teto-00 Omni using the
training Python environment and release snapshot.
