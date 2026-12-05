#!/usr/bin/env python3
"""Make a Pluto device tree for a bitstream that implements none of the ADI PL cores.

    python fw/strip_pl_dt.py docs/firmware/release_v0.39/fw/pluto.frm fw/build/revc_psonly.dtb [--fdt fdt@3] [--keep mwipcore]

Starting from one fdt@N of a stock pluto.frm, every node whose unit address lies in the PL window
(0x4000_0000 .. 0x7FFF_FFFF) is removed, except the ones named with --keep (default: the unused
`mwipcore@43c00000` window our registers use), plus the IIO TDD helper node that has no address of its own.
Aliases that point at removed nodes are dropped too. Drivers of the stock PL cores (axi_ad9361, axi_dmac,
axi_iic, axi_tdd, axi_quad_spi) would otherwise probe registers that do not exist; on the v0.39 kernel a
read that gets no AXI response is a bus abort that kills the deferred-probe worker and USB never comes up.
"""
import argparse
import sys

import fdt

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from repack_frm import load_image, parse_dtb  # noqa: E402

PL_LO, PL_HI = 0x4000_0000, 0x8000_0000

ap = argparse.ArgumentParser()
ap.add_argument("frm")
ap.add_argument("out")
ap.add_argument("--fdt", default="fdt@3", help="which device tree of the FIT (fdt@3 = Rev.C)")
ap.add_argument("--keep", action="append", default=["mwipcore"], help="node name prefixes to keep")
ap.add_argument("--also", action="append", default=["iio_axi_tdd"], help="extra node name prefixes to drop")
args = ap.parse_args()

itb, _ = load_image(args.frm)
root, _ = parse_dtb(itb)
tree = fdt.parse_dtb(root.child("images").child(args.fdt).prop("data"))

removed = []


def unit_addr(name: str):
    if "@" not in name:
        return None
    try:
        return int(name.split("@", 1)[1], 16)
    except ValueError:
        return None


def walk(node, path):
    for child in list(node.nodes):
        cpath = f"{path}/{child.name}"
        a = unit_addr(child.name)
        drop = (a is not None and PL_LO <= a < PL_HI) or any(child.name.startswith(p) for p in args.also)
        if any(child.name.startswith(k) for k in args.keep):
            drop = False
        if drop:
            node.remove_subnode(child.name)
            removed.append(cpath)
        else:
            walk(child, cpath)


walk(tree.root, "")
dropped_aliases = []
# /aliases (used by the kernel) and /__symbols__ (overlay labels; dangling entries are harmless but confusing)
for aliases in (tree.get_node("/aliases"), tree.get_node("/__symbols__")):
    if aliases is None:
        continue
    removed_names = {r.rsplit("/", 1)[-1] for r in removed}
    for prop in list(aliases.props):
        if isinstance(prop, fdt.PropStrings):
            target = str(prop.value if hasattr(prop, "value") else (prop.data[0] if prop.data else ""))
        elif isinstance(prop, fdt.PropBytes):          # pyfdt may keep alias strings as raw bytes
            target = bytes(prop.data).split(b"\0", 1)[0].decode(errors="replace")
        else:
            continue
        # match by full path, or by node name (the stock tree's tdd alias says /axi/... for a node under /amba)
        if any(target == r or target.startswith(r + "/") for r in removed) or target.rsplit("/", 1)[-1] in removed_names:
            aliases.remove_property(prop.name)
            dropped_aliases.append(f"{prop.name} -> {target}")
blob = tree.to_dtb(version=17)
open(args.out, "wb").write(blob)
print(f"wrote {args.out} ({len(blob)} bytes) from {args.fdt}")
print("removed nodes:", *removed, sep="\n  ")
print("dropped aliases:", *dropped_aliases, sep="\n  ")
