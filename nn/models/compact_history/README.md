# RBD1 compact pilot-history soft demapper

This bundle contains the three frozen compact pilot-history models from the 2026-12-08 physical experiment. The source SHA-256 values and original freeze-manifest digest are in `manifest.json`. Each modulation uses 45 feature bits, 48 axis thermometer bits, eight context neurons, a signed 8-bit head over 56 activations, and signed 6-bit soft outputs. The features include local and neighboring pilot history, spatial residual and previous-tone weight difference. All three models run without relative complex projection.

Run these commands from the release root to regenerate the KBDs, wire images, manifest and two feature/header RTL includes, then inspect a program with the existing KBD reader.

```sh
python3 nn/rich_bytecode.py
python3 host/kbd_image.py nn/models/compact_history/mod2.kbd
```

## Bytecode and datapath

The portable image uses the existing KBNNDENS v1 container, WRAM row records, and signed-16 AUX records. Major 9 introduces model kind 2, feature spec 5, 32 × 256-bit WRAM and 128 × 16-bit AUX geometry per bank. AUX words 0–15 hold two eight-word layer descriptors in the original field order (FLAGS, N_IN, N_OUT, W_BASE, A_BASE, SRC, DST, reserved). KBD descriptors and WRAM rows are the runtime program. The generated `.rbd` contains the expanded, little-endian register upload stream.

| Layer | FLAGS | Runtime evaluation |
|---|---:|---|
| Binary hidden | 0 | Four packed context neurons per issue, with a 45-bit input. Hidden bit is one when the XOR population count is at most the uploaded mismatch limit. DST=48 appends context to the axis thermometer. |
| Signed head | 14 | OUT, LAST and SIGNED8 flags. Read two rows per axis/pair from the weight-bin bank, one 56-bit coefficient bitplane per lane. The last descriptor word selects rounded shift 3. |

Both descriptors have relocatable WRAM base addresses. AUX 16–17 contain the quantizer schema ID. AUX 32+2r and 33+2r hold the 32-bit auxiliary operand of row r. In context rows, the four bytes contain four mismatch limits. In a low head row this operand is the signed bias minus the sum of the signed weights. The upper four coefficient planes use factors +16, +32, +64 and −128. For binary activation bits a, the MAC is `bias - sum(w) + 2*sum(w*a)`. The unused high eight bits of each stored 64-bit weight word are zero and contribute zero to both the masked sum and the folded bias. Pair zero restores the sign of the quantized axis, including exact zero. The output lane order is I0, Q0, I1, Q1, I2, Q2.

Weights, context decision thresholds and head biases are loaded at runtime. The bitstream implements the fixed two-layer schedule and the physical feature comparisons specified by the frozen schema. Changing the input thresholds/order or primary axis cutpoints requires regenerating the RTL and rebuilding the FPGA. The host checks the schema for every modulation before the first program write. Each hardware bank also validates the header, row count, descriptor geometry, reserved words and sequential write count before commit.

| Modulation | KBD bytes | Bus words | Engine clocks/tone | First-to-last output span for 572 consecutive inputs |
|---|---:|---:|---:|---:|
| QPSK | 501 | 176 | 10 | 5,710 |
| 16-QAM | 813 | 304 | 14 | 7,994 |
| 64-QAM | 1,125 | 432 | 18 | 10,278 |

These spans come from Verilator at the processing-clock interface. The last column covers 571 intervals. A 1,024-entry, 66-bit FIFO holds one context word, quantized I/Q, weight bin, resource-mask bit and modulation per tone. The Q-axis pass swaps the two magnitude thermometer groups and sets the axis bit. A session reset clears pending work and preserves loaded models. An engine reset invalidates all three banks.

## Register upload and selection

Register 61 and engine word 0xac01 identify RBD1 with 0x52424431. Upload bank m at 0xa000 + 1024m. The first 16 words contain ABI, modulation, schema, row count, descriptors and reserved padding. Each subsequent 16-word row contains eight little-endian 32-bit weight words, one auxiliary word, and seven zero words. Commit by writing m to 0xac00. Reading 0xac00 returns the resident mask. The loader verifies the KBD and source checksums, reproduces the wire bytes, and reads back every word before committing.

```sh
python3 host/provision_neural.py --ip <idle-radio-ip> --decoder on
python3 host/link_control.py --ip <running-radio-ip> neural --decoder on
```

On major9 bit 2 selects the rich demapper and includes the corrected equalizer. Bit 0 selects the corrected equalizer with the conventional max-log demapper. Compact model and wider research programs use separate feature schema IDs. The trained path is enabled only with full-band 0xff and comb4 pilots. The released major7 and major8 historical model tools use their respective firmware ABIs.

## Standalone regression

From the release root inside Omni on teto-00:

```sh
python3 sim/golden/rich_demod_vectors.py sim/build/rich
verilator --binary --timing -Wno-fatal -Irtl/xnor --top-module tb_rich_demod \
  --Mdir sim/build/rich/obj rtl/xnor/kbnn_popcnt_pipe.v rtl/xnor/kbnn_rich_demod.v sim/tb/tb_rich_demod.v
(cd sim/build/rich && ./obj/Vtb_rich_demod)
```

The test streams 572 random and boundary tones per modulation through the FPGA bus-loaded engine, checks every signed lane and resource-mask bit, and relocates the two layer regions of the 16-QAM KBD in the simulated upload. Its reference performs direct bipolar and signed-integer matrix products using the uncompressed trained JSON. The integrated `make -C sim neural MOD=0` link target accepts MOD=0, 1, or 2.
