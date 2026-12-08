# Experimental ROM-free clipped correction plane and training ablation

This experiment follows the three-radio training campaign without changing the
previously frozen model. It uses the same **physical training and validation**
splits; the prior test results were already observed, so those test codewords
were **not opened or used** in this exploratory ablation. No new air measurement,
FPGA implementation/timing closure, firmware flash, or W_SCALE change occurred.

## Exact interfaces

The design contains distinct neural paths:

1. **Plane / symbol correction:** a binary trunk produces 128 bipolar dots
   per subcarrier group. FPGA image words hold signed16 affine A, B. The RTL
   forms signed 33-bit `dot*A + 64*B`, arithmetic shifts by 12, saturates to
   `y ∈ [-512,511]` and uses unsigned address `y+512`. The installed fixed
   `TANH_FILE` ROM (1024 x signed16) returns
   `floor(2457.6*tanh(y/64)+0.5)` (Q2.13, approximately ±0.3 constellation
   units). This correction is saturating-added to signed16 equalized I/Q.
   A/B and the binary weights are image-programmable; the **ROM is not in
   the KBD image**. The RTL arithmetic shift is normative; legacy sidecar
   fields describe historical training scales and are not a substitute
   for the RTL's address arithmetic.
2. **Soft demapper:** already uses binary thermometer thresholds and signed
   int8 final head coefficients, int32 program bias, shift/round/clip and
   sign restoration, compiled over all signed8 LLR inputs and four reliability
   bins into **signed6** table entries. The FPGA loads these tables through
   its resident model windows. The existing classical fallback similarly
   clips signed8 baseline LLRs to [-32,31]. An intermediate signed8
   clipping followed by signed6 clipping is identical to direct signed6
   clipping if no additional operation intervenes; widening the LDPC input
   would be a separate change. No LDPC bit-width/rate/iteration change here.
3. **Host W_SCALE reliability MLP:** a distinct floating tanh model in the
   C host; it was not modified or ablated here.

### Candidate output activation

The primary hardware-friendly design is:

```
q = sat_signed8(y << s)         # [-128,127]
delta = sign_extend16(q) << 4   # Q2.13 correction [-2048,2032]
```

Training-only scale/slope calibration selected `s=1,2,0` for QPSK,
16-QAM and 64-QAM respectively. The maximum magnitude is intentionally
slightly smaller than the prior ROM. Signed8 internal activation codes
retain the existing signed16 correction interface. The activation stage
uses comparisons, constant shifts, an 8-bit register and optional
modulation-select mux; **no tanh or activation ROM/multiplier**. The
existing preceding affine multiplication is unchanged. Calibration
also explored full-range signed8 with input shifts 0/1/2 at output step
16; matched-bound ±77-code clip with output step 32 at shifts 0/1.
The comparison quantized tanh uses signed8 ROM codes
`sat8(floor(2457.6*tanh(y/64)/2^k+0.5)) << k`, for k=4,5.
Both q8 ROM variants use one signed8 lookup and a fixed left shift.

`rtl/xnor/kbnn_plane_activation.v` is an isolated synthesizable,
one-synchronous-sample stand-in for the previous ROM stage.
`optional_hardclip_wrapper.patch` replaces only the finalizer ROM stage
and registers in a **future experimental build**; it was not applied to
the active RTL. The patch's Vivado source-list addition is included.
There is also a signed16 ROM vector per variant for bit-compatible
**new-build** use with the current TANH_FILE mechanism, but a replacement
16-bit ROM does not deliver the ROM-free implementation.

## Dataset and selection

The live A/B/C dataset has 48 captures per modulation per split: all six
directed links, eight levels and independent payload seeds. Each split
has 8,448 QPSK, 17,664 16-QAM, and 26,112 64-QAM labelled codewords (e20,
LDPC six iterations, exact signed integer demapper/LDPC forward).
The reference is the previously frozen tuned bundle. It was trained
with historical/labelled simulation mixtures; **these activation
experiments use only the same new physical training split**, to isolate
the plane whose full features are not present in the simulation cache.
The unchanged older incumbent and tuned frozen model are evaluated as
fixed controls. All experiment input hashes and record IDs are retained.
No payload seeds or captures are moved between train/validation.

First, for each activation family, seven alternatives were searched
using the same frozen affine/soft parameters: 5 hardclip, 2 q8 tanh.
Use 12 codewords/capture (576 per modulation) fixed training probe to
screen, followed by full-training scoring of the best two configurations
in each family; exact both-enabled training BLER selects the family
configuration. Then refit only A/B for 64 steps, fixed LR=.05 and batch64,
T=4, with matched controls for legacy16, hardclip and q8 tanh.

Second, optimizer ablation of calibrated hardclip uses the *same
initial frozen tuned receiver*, affine-only parameters, 128 optimizer
steps; Adam, gradient norm clip=2.0, 50% plane-only and 50% both-enabled
physical minibatches. Schedule comparison:

| Trial | Initial affine LR | Batch | Decay | Training loss |
|---|---:|---:|---|---|
| fixed005_b64_T4 | 0.05 | 64 | none | T=4 |
| cosine010_b128_T4 | 0.10 | 128 | cosine to 5% | T=4 |
| cosine005_b256_T4 | 0.05 | 256 | cosine to 5% | T=4 |
| cosine020_b128_T2 | 0.20 | 128 | cosine to 5% | T=2 |
| cosine010_b128_robust | 0.10 | 128 | cosine to 5% | bounded T=4 |

The smooth block surrogate is mean softplus(logsumexp(-margin/T)),
where margin is decoded posterior multiplied by correct bit sign.
The robust variant transforms each nonnegative loss L to
`3*(1-exp(-L/3))` to limit gradients from unrecoverable blocks. These
are **training objectives**, not exact BLER. After comparison, an
additional bounded joint head/affine branch for QPSK and 16-QAM uses
batch256, T=4, cosine decay to 5%, affine LR 0.10; conservative head LR
0.02 (fixed thresholds) versus head LR 0.04 and threshold LR 0.025.
No joint fitting of selected 64-QAM identity soft head.

All optimizer schedules use the same 32 predetermined blocks per
capture for train and validation monitoring (1536 codewords per
split per modulation per mode). Probe seeds fixed across trials and
the repeat: training 20261209+mod; validation 20261309+mod.
Primary optimizer seed 20261209+mod; independent repeat optimizer
seed 20262209+mod. Curves use actual numeric steps
0,8,16,32,48,64,96,128, common monitor T=4 regardless of trained
objective, no smoothing. Exact BLER is separately counted.
Per-update sampled actual optimized loss, LR and gradient norm are
recorded in optimizer_losses.csv.

Validation ranking: evaluate step 0, best two nonzero checkpoints
on validation probe, and terminal step against full validation;
include step64 for fixed LR. Choose least exact both-enabled errors,
then sum remaining mode errors, then earlier step. The winning
schedule is independently repeated with the second seed; second
seed result is reported, **never used to replace the primary winner**.
For QPSK/16-QAM compare selected primary affine and joint winners
by same exact full-validation criterion. The final combined
experimental candidate merges these selected per-mod affine regions
and exported soft tables; the binary plane WRAM/trunk stays unchanged.

## Results

All counts below are full **validation**, not held-out or RF counters.
Equal-budget (64-step affine-only, LR .05) activation controls, both-on:

| Modulation | Frozen old tanh | Fixed legacy16 refit | Hardclip refit | Quantized tanh refit |
|---|---:|---:|---:|---:|
| QPSK | 2076 | 2076 | 2088 (clip16 ×2) | 2081 (qtanh16) |
| 16-QAM | 5464 | 5448 | 5406 (clip16 ×4) | 5453 (qtanh16) |
| 64-QAM | 7082 | 7076 | 6972 (clip16 ×1) | 7037 (qtanh32) |

The q8 tanh comparison still depends on a ROM. Hardclip removes the
ROM and is better on the validation counts for 16-QAM and 64-QAM
under this equal-budget comparison, slightly worse for QPSK.
Mode order off/off, off/LLR, plane/off, plane/LLR. Selected both-on:

| Modulation | Frozen tanh | Fixed LR 64-step hardclip | Best hardclip / step | Independent repeat |
|---|---:|---:|---|---:|
| QPSK (8,448) | 2076 | 2088 | 2072 / 96 (cosine LR .10 batch128) | 2080 / 96 |
| 16-QAM (17,664) | 5464 | 5406 | 5344 / 96 (joint binary, see LR above) | 5389 / 128 |
| 64-QAM (26,112) | 7082 | 6972 | 6957 / 32 (cosine LR .05 batch256) | 6975 / 0 |

Chosen full training/validation errors with all four correction modes:

| Modulation | Train errors (off, LLR, plane, both) | Validation errors (off, LLR, plane, both) | Both-on T4 train / val | BLER val-train gap |
|---|---|---|---|---:|
| QPSK | 2541, 2210, 2553, 2214 | 2398, 2065, 2429, 2072 | 1.5532 / 1.3985 | -1.68 pp |
| 16-QAM | 5959, 5736, 5478, 5364 | 5877, 5752, 5457, 5344 | 1.7048 / 1.7258 | -0.11 pp |
| 64-QAM | 6981, 6981, 7035, 7035 | 6906, 6906, 6957, 6957 | 1.6385 / 1.6113 | -0.30 pp |

These are split-level measured differences, not statistical evidence that
the trained model generalizes to new devices or channel distributions.

The jointly fitted 16-QAM candidate changes **4/20 binary cutpoints,
25 integer head weights, one bias, 368/2048 LUT addresses** relative to
the frozen tuned program. QPSK and 64-QAM optimize only plane affines;
64-QAM retains the exact identity soft head for all 3072 addresses.
That means plane-only and both-on scores are identical for 64-QAM;
its selected 6957 does not improve over conventional both-off 6906.
QPSK advantage versus frozen tanh (4 words) is too small to establish
reliable superiority; repeat is slightly worse than frozen. 16-QAM
improves on both seeds, but this is validation-selected, not a fresh
held-out claim. The 64-QAM repeat keeps its starting (untrained)
hardclip checkpoint.

Hardclip saturation at chosen checkpoints (full validation,
bit-lane counts; equalized I/Q coordinates repeat for higher bit classes):
- QPSK: 8997 / 10,813,440 codes clipped (0.083%); mean |delta| 164.34.
- 16-QAM: 87834 / 22,609,920 codes clipped (0.389%); mean |delta| 330.12.
- 64-QAM: 0 / 33,423,360 codes clipped; mean |delta| 27.16.
No affine addresses outside the existing 1024-address domain at these
checkpoints. Values remain sign-extended Q2.13 corrections, not
signed8 LDPC inputs. More saturation counts, including I/Q-add,
classical signed8 and final signed6 endpoints, are in each result JSON.

The common T=4 loss and exact BLER train/validation traces are
`hardclip_training.pdf` (source `plot_hardclip_training.py`), including
both seeds and fixed LR validation baseline. QPSK loss is near-flat;
16-QAM primary loss improves but its repeat trend differs; 64-QAM
loss/BLER is nonmonotonic and its repeat selects step zero. No
convergence or universal generalization claim is supported.

## Reproduction

Inside teto-00 Omni, from the release root:
```sh
D=/home/omni/code/data
C=$D/pluto_waterfall_abc8_live_20261208
F=$D/pluto_abc8_tune_20261208_v1/frozen
I=$C/release/nn/models/bidirectional_waterfall
A=$D/new_activation_ablation
H=$D/new_hardclip_optimizer
J=$D/new_hardclip_joint
P=/home/omni/venvs/kbnn/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
# Set CUDA_VISIBLE_DEVICES=0 for mod0/mod2 and 1 for mod1.
for m in 0 1 2; do
  "$P" nn/activation_ablation.py "$C" "$A" --mod "$m" --initial "$I" --tuned "$F"
  "$P" nn/train_hardclip_receiver.py "$C" "$H" --mod "$m" --initial "$I" --tuned "$F" --ablation "$A"
done
for m in 0 1; do
  "$P" nn/train_joint_hardclip_receiver.py "$C" "$J" --mod "$m" --initial "$I" --tuned "$F" --ablation "$A"
done
```

Use fresh experiment roots. Copy resulting mod directories to
activation_controls, optimizer_affine, optimizer_joint, preserving
their logs and input hashes. Exact executed source is retained in
each of those trees. Run `summarize_hardclip.py` with NumPy,
`plot_hardclip_training.py` with Matplotlib. They generate compact
curves, summary tables and `experimental_hardclip_candidate`.
No previously frozen model is overwritten.

RTL verification on teto-00:
```sh
# From rtl_parity/ (expected hex files included):
verilator --binary --timing --top-module tb_plane_activation -j 4 \
  /path/to/release/rtl/xnor/kbnn_plane_activation.v \
  /path/to/release/sim/tb/tb_plane_activation.v
./obj_dir/Vtb_plane_activation
yosys -Q -p 'read_verilog /path/to/release/rtl/xnor/kbnn_plane_activation.v; chparam -set MODE 1 -set PER_MOD_SHIFT 1 kbnn_plane_activation; hierarchy -top kbnn_plane_activation; proc; opt; check; stat'
```
Verilator 5.032: **11,264 exact activation outputs passed** (8 configs
and 3 modulation shifts, all 1024 addresses). Experimental substituted
wrapper lint passed; this is not a complete radio simulation.
Yosys 0.52 generic elaboration (not FPGA mapping or timing closure):
0 memories, 0 memory bits, no multiplication cells, 13 generic
cells including comparisons, muxes, one register, and subtraction.
The preceding affine multiply remains. Actual LUT/BRAM/DSP/timing
claims require subsequent synthesis and routed implementation.

Every variant verifies exported affine values, all compiled soft LUT
addresses, signed16 ROM serialization, and all four mode forward
LLRs on validation probe after reload. The combined image merge
checks each per-mod affine slice and program hash. The experimental
candidate includes SHA256SUMS and incompatible-with-legacy metadata.
**It must not be loaded into the current shipped tanh bitstream as
though it were a hardclip model.** New matching FPGA build and actual
full-link validation are required before external use.

### Files

- `activation_controls/`: training-only scale search, fixed
  incumbent/tuned activation controls and equal-budget 64-step refits.
- `optimizer_affine/`, `optimizer_joint/`: raw per-capture probe
  curves, per-update optimized loss, validation finalists, selections,
  independent repeat, exported programs and source/hash records.
- `hardclip_summary.json` / `.csv`: compact full metrics and hyperparameters.
- `hardclip_curves.csv`: aggregated capture-balanced measured probes.
- `rtl_parity/`: exact expected vectors, simulation, lint and generic
  synthesis logs. `optional_hardclip_wrapper.patch`: opt-in RTL patch.
