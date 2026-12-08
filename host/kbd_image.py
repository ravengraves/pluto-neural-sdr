#!/usr/bin/env python3
"""`.kbd` engine image format (docs/BNN_DEC_INTERFACE.md section 6): reader/writer shared by the host loader
(host/pluto_bnn.py), the RTL golden (sim/golden/bnn_dec_golden.py) and the exporter.

    hdr, rows, aux = read_kbd(path)      rows: {wram_row: int(VW bits)}, aux: {addr: s16}
    write_kbd(path, hdr, rows, aux)      hdr: dict with the header fields (missing ones default)
"""
from __future__ import annotations

import struct
from pathlib import Path

MAGIC = b"KBNNDENS"
FORMAT_VERSION = 1
FEATURE_SPEC_VERSION = 1
HW_VERSION_MIN = 0x00040000
HDR = struct.Struct("<8sHHIHHHHHHBBHI20s8s")       # 64 bytes
assert HDR.size == 64
REC_ROW, REC_AUX, REC_PROG, REC_END = 1, 2, 3, 0xFF
DEFAULTS = dict(format_version=FORMAT_VERSION, feature_spec_version=FEATURE_SPEC_VERSION, hw_version_min=HW_VERSION_MIN,
                vw=256, levels=4, wdepth=1024, xdepth=2048, n_features=81, n_outputs=128, model_kind=1, mod=1,
                sha1=b"\0" * 20)


# VERSION major -> feature_spec_version its BNN wrapper implements (docs/BNN_DEC_INTERFACE.md sections 8 and 9): v1 on major 4,
# v3 on 5 and 6, v4 (TDD pilot-pattern ages in f53 / f60..62) on 7
FEATURE_SPEC_OF_MAJOR = {4: 1, 5: 3, 6: 3, 7: 4, 8: 4}
HARDCLIP_MAJOR = 8
HARDCLIP_ABI = 0x48430421
HARDCLIP_VERSION_MIN = 0x00080000
DEFAULT_MODELS = Path(__file__).resolve().parents[1] / 'nn/models/hardclip_multicast'
LEGACY_MODELS = Path(__file__).resolve().parents[1] / 'nn/models/bidirectional_waterfall'


def activation_for_header(hdr):
    """KBD major is an activation ABI, not merely a minimum clock/software version."""
    major = (hdr['hw_version_min'] >> 16) & 255
    if major not in FEATURE_SPEC_OF_MAJOR:
        raise ValueError(f'unknown plane ABI major {major}')
    return 'hardclip' if major == HARDCLIP_MAJOR else 'tanh'



def hw_compat(version: int, hdr: dict | None, need: int = 0x00050000,
              plane_activation: int | None = None) -> str | None:
    """None when a bitstream of `version` can run the image (hdr None: any image of the BNN path), else the reason. The image needs
    VERSION >= hw_version_min of the same major, and the major's feature spec (a v3 image on a v4 wrapper and vice versa is refused)."""
    major = (version >> 16) & 0xFF                          # VERSION 0x00MMmmpp (bit 8 = MODEM_FULL flag)
    if major == HARDCLIP_MAJOR and plane_activation != HARDCLIP_ABI:
        return f'bitstream VERSION 0x{version:08x} lacks exact hardclip plane signature 0x{HARDCLIP_ABI:08x}'
    if hdr is None:
        return None if version >= need else f"bitstream VERSION 0x{version:08x} has no BNN path of this kind (needs >= 0x{need:08x})"
    need = hdr["hw_version_min"]
    if major != (need >> 16) & 0xFF or version < need:
        return f"bitstream VERSION 0x{version:08x} does not support this image (needs 0x{need:08x}, same major)"
    spec = FEATURE_SPEC_OF_MAJOR.get(major)
    if spec != hdr["feature_spec_version"]:
        return f"image feature spec v{hdr['feature_spec_version']} but the bitstream (VERSION 0x{version:08x}) implements v{spec}"
    return None


def s16(v: int) -> int:
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def write_kbd(path: str, hdr: dict, rows: dict[int, int], aux: dict[int, int]) -> None:
    h = dict(DEFAULTS); h.update(hdr)
    nb = h["vw"] // 8
    recs = []
    for row in sorted(rows):
        bits = rows[row] & ((1 << h["vw"]) - 1)
        recs.append(struct.pack("<BH", REC_ROW, row) + bits.to_bytes(nb, "little"))
    # contiguous AUX runs as blocks
    addrs = sorted(aux)
    i = 0
    while i < len(addrs):
        j = i
        while j + 1 < len(addrs) and addrs[j + 1] == addrs[j] + 1 and j - i < 4000:
            j += 1
        vals = [aux[a] for a in addrs[i:j + 1]]
        recs.append(struct.pack("<BHH", REC_AUX, addrs[i], len(vals)) + struct.pack(f"<{len(vals)}h", *[s16(v) for v in vals]))
        i = j + 1
    recs.append(bytes([REC_END]))
    payload = b"".join(recs)
    sha = h["sha1"] if isinstance(h["sha1"], (bytes, bytearray)) else bytes.fromhex(h["sha1"])
    head = HDR.pack(MAGIC, h["format_version"], h["feature_spec_version"], h["hw_version_min"], h["vw"], h["levels"],
                    h["wdepth"], h["xdepth"], h["n_features"], h["n_outputs"], h["model_kind"], h["mod"], len(recs),
                    len(payload), sha, b"\0" * 8)
    with open(path, "wb") as fh:
        fh.write(head + payload)


def read_kbd(path: str) -> tuple[dict, dict[int, int], dict[int, int]]:
    data = open(path, "rb").read()
    f = HDR.unpack(data[:HDR.size])
    if f[0] != MAGIC:
        raise ValueError(f"{path}: not a .kbd image (magic {f[0]!r})")
    hdr = dict(format_version=f[1], feature_spec_version=f[2], hw_version_min=f[3], vw=f[4], levels=f[5], wdepth=f[6],
               xdepth=f[7], n_features=f[8], n_outputs=f[9], model_kind=f[10], mod=f[11], n_records=f[12],
               payload_bytes=f[13], sha1=f[14].hex())
    if hdr["format_version"] != FORMAT_VERSION:
        raise ValueError(f"{path}: image format version {hdr['format_version']}, reader supports {FORMAT_VERSION}")
    nb = hdr["vw"] // 8
    rows: dict[int, int] = {}
    aux: dict[int, int] = {}
    p = HDR.size
    while p < len(data):
        t = data[p]; p += 1
        if t == REC_END:
            break
        if t == REC_ROW:
            (row,) = struct.unpack_from("<H", data, p); p += 2
            rows[row] = int.from_bytes(data[p:p + nb], "little"); p += nb
        elif t == REC_AUX:
            addr, cnt = struct.unpack_from("<HH", data, p); p += 4
            vals = struct.unpack_from(f"<{cnt}h", data, p); p += 2 * cnt
            for k, v in enumerate(vals):
                aux[addr + k] = v
        elif t == REC_PROG:
            e = data[p]; p += 1
            words = struct.unpack_from("<8H", data, p); p += 16
            for k, v in enumerate(words):
                aux[8 * e + k] = s16(v)
        else:
            raise ValueError(f"{path}: unknown record type {t} at byte {p - 1}")
    return hdr, rows, aux


if __name__ == "__main__":
    import sys
    h, r, a = read_kbd(sys.argv[1])
    print(h)
    print(f"{len(r)} WRAM rows, {len(a)} AUX words")
