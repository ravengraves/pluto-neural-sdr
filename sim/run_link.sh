#!/usr/bin/env bash
# Full-link simulation: RTL TX -> Python channel -> RTL RX -> byte check. Run from pluto/.
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-python3}
SYNC_THR=${SYNC_THR:-48}; SYNC_MARGIN=${SYNC_MARGIN:-69}; SYNC_CTL=${SYNC_CTL:-0}   # sync detector settings as the host writes them (the adaptive detector's 48 / 69); CHAN_EXTRA: extra link_channel.py arguments
MOD=${MOD:-1}; EBLK=${EBLK:-20}; NSYM=${NSYM:-14}; SNR=${SNR:-22}; CFO=${CFO:-0.15}
# BAND = active subcarrier groups (hex, ff = full width); RS = RS density 0 comb4 / 1 comb2 (docs/TDD.md section 2; the sync TS is always on); GAP = TDD bursts: samples
# of silence after every frame (0 = continuous), GRID = 1: the receiver as a TDD role sets it (SYNC_CTL[15] on);
# NSEG = payload segments
BAND=${BAND:-ff}; RS=${RS:-0}; GAP=${GAP:-0}; GAP2=${GAP2:-0}; REP=${REP:-0}; BURST=${BURST:-1}; GRID=${GRID:-0}; NSEG=${NSEG:-40}; WARM=${WARM:-6}; LOST=${LOST:-0}   # WARM: leading segments the check tolerates losing, LOST: later ones
# At e20, full-band QPSK carries 11 payload segments per frame.
if [[ "$MOD" == 0 ]]; then
  NFRAMES=${NFRAMES:-4}
else
  NFRAMES=${NFRAMES:-2}
fi
REP_PHASE=${REP_PHASE:-0}
IV="${SYS_CC:-iverilog} -g2005 -Wno-timescale -Wno-sensitivity-entire-array -I rtl/ofdm -I rtl/xnor"; RUN=${SYS_RUN:-vvp}   # Verilator via the Makefile (SYS_CC / SYS_RUN)
RTL_TX="rtl/crc/kbnn_crc.v rtl/ldpc/kbnn_ldpc_enc.v rtl/modem/kbnn_tx_framer.v rtl/ofdm/kbnn_gold_seq.v rtl/ofdm/kbnn_re_mask.v rtl/mod/kbnn_qam_map.v rtl/modem/kbnn_tx_grid.v rtl/fft/kbnn_fft_mem.v rtl/fft/kbnn_fft_shared.v rtl/ofdm/kbnn_cp_insert.v rtl/modem/kbnn_tx_top.v"
RTL_RX="rtl/common/kbnn_recip.v rtl/common/kbnn_async_fifo.v rtl/crc/kbnn_crc.v rtl/ldpc/kbnn_ldpc_dec.v rtl/fft/kbnn_fft_mem.v rtl/fft/kbnn_fft_shared.v rtl/ofdm/kbnn_cp_remove.v rtl/ofdm/kbnn_gold_seq.v rtl/ofdm/kbnn_chan_eq.v rtl/ofdm/kbnn_pilot_history.v rtl/sync/kbnn_cordic_atan.v rtl/sync/kbnn_nco_mixer.v rtl/sync/kbnn_sincos.v rtl/sync/kbnn_sc_sync.v rtl/mod/kbnn_llr_demap.v rtl/ofdm/kbnn_re_mask.v rtl/modem/kbnn_rx_deframer.v rtl/xnor/kbnn_popcnt_pipe.v rtl/xnor/kbnn_rich_demod.v rtl/modem/kbnn_rx_top.v"
mkdir -p sim/build
# payload: enough bytes for the frames (data REs per frame * bits / E blocks * 78 bytes)
NBYTES=$(( 78 * NSEG ))
$PY sim/golden/tx_chain_golden.py --out sim/vectors --symbols $NSYM --mod $MOD --e-blocks $EBLK >/dev/null
# the golden writes 78*nblocks bytes for one frame; extend to NBYTES by repeating deterministic bytes
$PY - <<PYEOF
import random
random.seed(77)
with open('sim/vectors/tx_chain_bytes.hex','w') as fh:
    for i in range($NBYTES): fh.write(f"{random.randrange(256):02x}\n")
PYEOF
$IV -P tb_tx_dump.BYTE_GAPS=${BYTE_GAPS:-0} -P tb_tx_dump.GRID_TRACE=${GRID_TRACE:-0} -P tb_tx_dump.BAND=8\'h$BAND -P tb_tx_dump.RS=$RS -P tb_tx_dump.GAP=$GAP -P tb_tx_dump.BURST=$BURST -P tb_tx_dump.GAP2=$GAP2 -P tb_tx_dump.REP=$REP -P tb_tx_dump.MOD=$MOD -P tb_tx_dump.EBLK=$EBLK -P tb_tx_dump.NSYM_FRAME=$NSYM -P tb_tx_dump.NFRAMES=$NFRAMES -P tb_tx_dump.NBYTES=$NBYTES -o sim/build/tb_tx_dump.vvp $RTL_TX sim/tb/tb_tx_dump.v
$RUN -N sim/build/tb_tx_dump.vvp | tail -1
$PY sim/golden/link_channel.py channel --snr $SNR --cfo $CFO ${CHAN_EXTRA:-}
RXLEN=$(sed -n 1p sim/build/link_meta.txt | cut -d' ' -f2); S2=$(sed -n 6p sim/build/link_meta.txt | cut -d' ' -f2); WS=$(sed -n 7p sim/build/link_meta.txt | cut -d' ' -f2)
# equaliser constants: SIGMA2_Q / WSCALE_Q override the channel script's nominal pair (e.g. the board's fixed 0.01 pair
# 671089 / 25600, or a value derived from the RX_NOISE lines of a previous run: sim/link_sigma2.sh)
S2=${SIGMA2_Q:-$S2}; WS=${WSCALE_Q:-$WS}
echo "equaliser constants: SIGMA2 $S2 W_SCALE $WS"
BNNDEF=""
if [[ -n "${BNN_IMAGE:-}" || -n "${DECODER_MODEL:-}" ]]; then
  echo "This receiver uses RICH_MODEL=path/to/modN.rbd. Legacy plane/LUT inputs are incompatible." >&2
  exit 2
fi
if [[ -n "${RICH_MODEL:-}" ]]; then
  "$PY" - "$RICH_MODEL" "$MOD" <<'PYRBD'
import struct
import sys
from pathlib import Path
data=Path(sys.argv[1]).read_bytes()
mod=int(sys.argv[2])
if len(data)!=4*(176+128*mod) or struct.unpack_from('<2I',data)!=(0x52424431,mod):
    raise ValueError('RBD1 image length or modulation mismatch')
Path('sim/vectors/rich.hex').write_text(''.join(f'{word:08x}\n' for word, in struct.iter_unpack('<I',data)))
PYRBD
  BNNDEF="-DTB_RICH_DEMOD"
fi
$IV $BNNDEF -P tb_rx_link.LDPC_P=${LDPC_P:-16} -P tb_rx_link.BAND=8\'h$BAND -P tb_rx_link.RS=$RS -P tb_rx_link.GRID=$GRID -P tb_rx_link.REP=$REP -P tb_rx_link.REP_PHASE=$REP_PHASE -P tb_rx_link.MOD=$MOD -P tb_rx_link.EBLK=$EBLK -P tb_rx_link.NSYM_FRAME=$NSYM -P tb_rx_link.RXLEN=$RXLEN -P tb_rx_link.SIGMA2=$S2 -P tb_rx_link.WSCALE=$WS -P tb_rx_link.SYNC_CFG=$(( (SYNC_MARGIN << 8) | SYNC_THR )) -P tb_rx_link.SYNC_CTL=$SYNC_CTL -o sim/build/tb_rx_link.vvp $RTL_RX sim/tb/tb_rx_link.v
$RUN -N sim/build/tb_rx_link.vvp | tee sim/build/tb_rx_link.out | tail -1
echo "noise estimate: $(grep -c '^RX_NOISE' sim/build/tb_rx_link.out) RX_NOISE updates (sim/build/tb_rx_link.out)"
$PY sim/golden/link_channel.py check --warm $WARM --lost $LOST
