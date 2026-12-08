# Equal-airtime multicast receiver waterfalls

Two ADALM-Pluto radios, spaced approximately 2 m apart on a benchtop, sent independent randomized UDP payloads in both directions on one 906 MHz channel. The NR (B) and UE (C) each transmitted two data frames per superframe. The NR owned slot 0, which also carries the reference, and the UE owned slots 1 and 2. Both ran full band, one transmission per block, e20 coding and six LDPC iterations. The host reliability estimator was disabled. The plane enable and soft-demapper enable were independently set over AXI on both receivers.

For each firmware, the experiment used five repetitions, three modulations, nine TX hardware gains per direction and four receiver modes. Each two-second phase offered 200 seeded 256-byte packets per sender. The four modes and both firmware sessions shared the payload seed for each run, modulation, gain and direction. Modulation and gain order varied by repetition. A pre-sweep selected each direction's gains across the packet delivery transition. If a weak reference delayed the requested neural mode, both radios reacquired at −12 dB before returning to their target gains and settling for 1.8 s. Measurements started after settling. TX gain is the AD936x hardware setting in dB. The experiment did not measure radiated power.

## Reading the figures

- **BLER versus TX gain** averages the available two-second BLER estimates at each gain. Whiskers show one standard error where both ends fit on the log axis. An open downward triangle marks zero errors at the one-error plotting level.
- **BLER versus pilot SNR** pools bad and observed blocks within 0.5 dB bins with at least three contributing windows. Each window's SNR is the mean of valid register samples in dB. The receiver was sampled every 100 ms. A sample requires decoded-block activity, consistent noise reads, and a positive linear estimate from twice the signal register divided by the noise register minus one. This estimate includes synchronization and channel-tracking error.
- **UDP packet loss versus TX gain** counts every offered datagram, including complete outages. Delivery required the matching on-air source tag and exact payload bytes. Each phase allowed up to 0.6 s for the final packets to clear the bridge. BLER counts only blocks that reached the receiver counters, including idle blocks. In particular, a lost frame header can drop UDP traffic without producing a CRC failure. A window with zero observed blocks has no BLER estimate.

[TX gain waterfall](hardclip/duplex_tx_gain.pdf) · [Pilot SNR waterfall](hardclip/duplex_pilot_snr.pdf) · [Packet loss waterfall](hardclip/duplex_udp_delivery.pdf) · [Per-phase measurements](hardclip/phases.csv) · [Gain means and standard deviations](hardclip/tx_gain_summary.csv) · [Each stage versus bypass](hardclip/mode_vs_off.csv)

## Hard-clip benchtop results

Five paired repetitions compared all four enable settings at nine gains per modulation in each direction on the approximately 2 m bench. The changes below compare both stages enabled with both bypassed. Each repetition contributes one equally weighted mean over gains where both modes observed blocks. SD and two-sided 95% Student t intervals use the five repetition-level differences. A negative change favors the neural receiver.

| Direction | Modulation | Both off BLER (%) | Both on BLER (%) | Paired change ± SD (pp) | 95% interval (pp) | Matched gains |
|---|---|---:|---:|---:|---:|---:|
| NR to UE | QPSK | 0 | 0.0011 | +0.0011 ± 0.0024 | [−0.0019, +0.0041] | 45/45 |
| NR to UE | 16-QAM | 0.59 | 0.29 | -0.30 ± 0.10 | [-0.42, -0.18] | 45/45 |
| NR to UE | 64-QAM | 6.08 | 6.46 | +0.38 ± 0.49 | [-0.22, +0.98] | 45/45 |
| UE to NR | QPSK | 1.77 | 1.42 | -0.35 ± 1.30 | [-1.96, +1.27] | 45/45 |
| UE to NR | 16-QAM | 3.87 | 2.62 | -1.26 ± 0.31 | [-1.65, -0.87] | 45/45 |
| UE to NR | 64-QAM | 35.46 | 36.54 | +1.08 ± 0.40 | [+0.59, +1.58] | 45/45 |

The receivers counted 10,680,106 blocks across 1,080 directional windows. Every window contributed a BLER and pilot-SNR estimate. Receiver counters remained continuous throughout, including 463 sampling intervals where the UE's separate TX counter restarted. The bypassed downlink QPSK receiver counted zero bad blocks, yet lost 21.98% of the offered datagrams. Most of the downlink QPSK losses therefore occurred outside the counted decoder failures.

Both stages reduced observed 16-QAM BLER in each direction. They increased 64-QAM BLER on the uplink. The QPSK intervals and the downlink 64-QAM interval included zero. These are individual paired intervals for this bench session. [Per-mode means, standard deviations and packet loss](hardclip/paired_summary.csv)

## Firmware comparison

The reference used the addressed multicast image with the tuned tanh plane. The release uses the shift-and-clip plane and its validation-selected weights. Its firmware also fixes block-energy ownership and preserves receiver counters across header reacquisition. The sessions ran sequentially. Their differences include changes in the FPGA, weights and channel conditions. After subtracting each firmware's own bypass result, all six hard-clip versus tanh intervals included zero. The experiment resolved neither a change due to activation alone nor equivalence within a specified margin.

[Matched reference phases](tanh/phases.csv) · [Cross-session differences](activation_comparison.csv) · [Validation training curves](../../training/activation_ablation_raw/README.md)

## Reproducing the measurements

From this directory, rebuild the release plots from the published phase table with Python, NumPy, SciPy and Matplotlib.

```sh
python3 tools/plot_duplex.py hardclip/phases.csv figures
python3 tools/paired_table.py figures figures/paired_summary.csv
python3 tools/compare_activation.py tanh/phases.csv hardclip/phases.csv comparison.csv
```

For a new physical campaign, provision two idle radios with the same qualified firmware and model. Build the release UDP bridge. Set RELEASE to the release checkout, OUT to a new capture directory, and HUB and UE to the radio IPs. The recorder uses the USB-connected host's libiio Python environment. The supplied grid reproduces the tested bench settings.

```sh
PLUTO_CTL=udp python3 tools/duplex_waterfall.py --release "$RELEASE" \
  --models "$RELEASE/nn/models/hardclip_multicast" --out "$OUT" \
  --grid gains_epochs.json --hub "$HUB" --ue "$UE" --activation hardclip
python3 tools/verify_campaign.py "$OUT"
python3 tools/plot_duplex.py "$OUT" figures
```

The hard-clip recorder resumed during repetition 3 QPSK after the host process stopped. It retained completed four-mode gain groups and repeated the unfinished group using the original payload seeds. The reference recorder also resumed after a weak-link mode change. The verification step checks every expected phase and seed.

The raw two-radio trial files and bridge logs are archived in the experiment directory `pluto_multicast_activation_paper_20261208/{hardclip,tanh}`. Each firmware directory in this release includes a verification summary and checksums for its corresponding raw files. Analysis reconstructs receiver counters from the raw register snapshots independently of the opposite-direction TX counters.
