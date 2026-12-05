"""Integer golden demapper used by capture replay."""
import numpy as np
import dec_loss
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'sim/golden'))
from mod_golden import INV_A, gray_points


def raw_llr(mod, eq):
    """Vectorized golden demapper raw LLR, in exact Q4.11 integer units."""
    u = np.clip((eq.astype(np.int64) * INV_A[mod]) >> 15, -32768, 32767)
    pts = gray_points(mod)
    out = []
    for bit in range(dec_loss.NBITS[mod]//2):
        d0 = np.minimum.reduce([(u-p*2048)**2 for p,b in pts.items() if b[bit] == 0])
        d1 = np.minimum.reduce([(u-p*2048)**2 for p,b in pts.items() if b[bit] == 1])
        # Differences divisible by 2048; exactly comp_llr() golden arithmetic.
        out.append((d1-d0)//2048)
    return np.stack(out, -1).transpose(0, 1, 3, 2).reshape(*eq.shape[:2], -1)


