#!/usr/bin/env python3
"""Regenerate the paper's vector figures into figures/ (titles omitted; they are in the LaTeX captions).
Block diagrams: docs/figures/draw_*.py with PAPER_FIG_DIR set. Training plots: docs/training/plot_*.py with
savefig redirected to PDF. Floorplans: draw_floorplan_print.py. Needs pycairo and matplotlib."""
import os, runpy, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
OUT = HERE / "figures"
OUT.mkdir(exist_ok=True)

env = dict(os.environ, PAPER_FIG_DIR=str(OUT))
for name in ("draw_modem", "draw_history_demapper"):
    subprocess.run([sys.executable, str(ROOT / "docs" / "figures" / f"{name}.py")], env=env, check=True)

import matplotlib
matplotlib.use("Agg")
from matplotlib.figure import Figure

def savefig_pdf(self, path, **kw):
    if self._suptitle is not None:
        self._suptitle.set_text("")
    for ax in self.axes:           # panel titles move to the caption
        ax.set_title(""); ax.set_title("", loc="left")
    Figure._orig_savefig(self, OUT / (Path(path).stem + ".pdf"), facecolor="white")

Figure._orig_savefig, Figure.savefig = Figure.savefig, savefig_pdf
for name in ("plot_compact_history",):
    runpy.run_path(str(ROOT / "docs" / "training" / f"{name}.py"), run_name="__main__")

subprocess.run([sys.executable, str(HERE / "draw_floorplan_print.py")], check=True)
# On-air BLER versus pilot SNR (figure, macros, table bodies) from the repository snapshot of the campaign;
# run docs/rich_runtime/waterfall/waterfall_stats.py without --snapshot-only to refresh the snapshot first.
subprocess.run([sys.executable, str(ROOT / "docs" / "rich_runtime" / "waterfall" / "waterfall_stats.py"), "--snapshot-only"],
               check=True)
# Power, energy and throughput macros for the implementation section.
subprocess.run([sys.executable, str(ROOT / "docs" / "rich_runtime" / "power" / "energy.py")], check=True)
print(sorted(p.name for p in OUT.glob("*.pdf")))
