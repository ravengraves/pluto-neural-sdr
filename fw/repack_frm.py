#!/usr/bin/env python3
"""Inspect or rebuild a PlutoSDR firmware image (pluto.frm) with a custom FPGA bitstream.

pluto.frm = FIT image (a flattened device tree, "pluto.itb") followed by 32 hex chars of its md5 and a
newline (see plutosdr-fw Makefile and the on-target /sbin/update_frm.sh, which strips the last 33
bytes, checks the md5, greps for the FRM_MAGIC string and dd's the ITB into /dev/mtdblock3).

Commands
  inspect <frm|itb>                  list images, sizes, hashes and configurations
  repack  <frm> --bit system_top.bit [--dtb FILE[=fdt@3]] -o out.frm
          replace /images/fpga@1 data (and optionally one fdt@N) and refresh their md5 hash values
  extract <frm> --image fpga@1 -o file   write one image's data to a file

Only the standard library is used (no libfdt), so this also runs on a minimal host.
"""
from __future__ import annotations

import argparse
import hashlib
import struct
import sys

FDT_MAGIC = 0xD00DFEED
FDT_BEGIN_NODE, FDT_END_NODE, FDT_PROP, FDT_NOP, FDT_END = 1, 2, 3, 4, 9


class Node:
    def __init__(self, name: str):
        self.name = name
        self.props: list[tuple[str, bytes]] = []
        self.children: list["Node"] = []

    def child(self, name: str) -> "Node | None":
        for c in self.children:
            if c.name == name:
                return c
        return None

    def prop(self, name: str) -> bytes | None:
        for n, v in self.props:
            if n == name:
                return v
        return None

    def set_prop(self, name: str, value: bytes) -> None:
        for i, (n, _) in enumerate(self.props):
            if n == name:
                self.props[i] = (n, value)
                return
        self.props.append((name, value))


def parse_dtb(blob: bytes) -> tuple[Node, dict]:
    (magic, totalsize, off_struct, off_strings, off_mem_rsv, version, last_comp, boot_cpu,
     size_strings, size_struct) = struct.unpack(">10I", blob[:40])
    if magic != FDT_MAGIC:
        raise SystemExit("not a flattened device tree / FIT image (bad magic)")
    strings = blob[off_strings:off_strings + size_strings]
    pos = off_struct
    stack: list[Node] = []
    root: Node | None = None

    def rd32() -> int:
        nonlocal pos
        v = struct.unpack(">I", blob[pos:pos + 4])[0]
        pos += 4
        return v

    while True:
        tok = rd32()
        if tok == FDT_BEGIN_NODE:
            end = blob.index(b"\0", pos)
            name = blob[pos:end].decode()
            pos = (end + 1 + 3) & ~3
            node = Node(name)
            if stack:
                stack[-1].children.append(node)
            else:
                root = node
            stack.append(node)
        elif tok == FDT_END_NODE:
            stack.pop()
        elif tok == FDT_PROP:
            length = rd32()
            nameoff = rd32()
            value = blob[pos:pos + length]
            pos = (pos + length + 3) & ~3
            nend = strings.index(b"\0", nameoff)
            stack[-1].props.append((strings[nameoff:nend].decode(), value))
        elif tok == FDT_NOP:
            continue
        elif tok == FDT_END:
            break
        else:
            raise SystemExit(f"bad FDT token {tok} at {pos}")
    header = dict(version=version, last_comp=last_comp, boot_cpu=boot_cpu,
                  mem_rsv=blob[off_mem_rsv:off_struct])
    assert root is not None
    return root, header


def build_dtb(root: Node, header: dict) -> bytes:
    strings = bytearray()
    str_off: dict[str, int] = {}
    struct_blob = bytearray()

    def add_string(s: str) -> int:
        if s not in str_off:
            str_off[s] = len(strings)
            strings.extend(s.encode() + b"\0")
        return str_off[s]

    def emit(node: Node) -> None:
        struct_blob.extend(struct.pack(">I", FDT_BEGIN_NODE))
        nm = node.name.encode() + b"\0"
        struct_blob.extend(nm + b"\0" * ((-len(nm)) % 4))
        for name, value in node.props:
            struct_blob.extend(struct.pack(">III", FDT_PROP, len(value), add_string(name)))
            struct_blob.extend(value + b"\0" * ((-len(value)) % 4))
        for c in node.children:
            emit(c)
        struct_blob.extend(struct.pack(">I", FDT_END_NODE))

    emit(root)
    struct_blob.extend(struct.pack(">I", FDT_END))
    mem_rsv = header["mem_rsv"] if header["mem_rsv"] else struct.pack(">QQ", 0, 0)
    off_mem_rsv = 40
    off_struct = off_mem_rsv + len(mem_rsv)
    off_strings = off_struct + len(struct_blob)
    total = off_strings + len(strings)
    hdr = struct.pack(">10I", FDT_MAGIC, total, off_struct, off_strings, off_mem_rsv, header["version"],
                      header["last_comp"], header["boot_cpu"], len(strings), len(struct_blob))
    return bytes(hdr) + bytes(mem_rsv) + bytes(struct_blob) + bytes(strings)


def cstr(v: bytes | None) -> str:
    return v.rstrip(b"\0").decode(errors="replace") if v else ""


def load_image(path: str) -> tuple[bytes, bytes | None]:
    data = open(path, "rb").read()
    if data[:4] == struct.pack(">I", FDT_MAGIC):
        totalsize = struct.unpack(">I", data[4:8])[0]
        if len(data) >= totalsize + 33 and data[totalsize + 32:totalsize + 33] in (b"\n", b""):
            return data[:totalsize], data[totalsize:totalsize + 33]
        return data[:totalsize], None
    raise SystemExit("unrecognised file")


def cmd_inspect(args) -> None:
    itb, suffix = load_image(args.file)
    root, _ = parse_dtb(itb)
    print(f"FIT size {len(itb)} bytes; description: {cstr(root.prop('description'))}; magic: {cstr(root.prop('magic'))}")
    if suffix:
        md5 = hashlib.md5(itb).hexdigest()
        print(f"frm md5 suffix {suffix[:32].decode()} ({'OK' if suffix[:32].decode() == md5 else 'MISMATCH ' + md5})")
    images = root.child("images")
    for img in images.children if images else []:
        data = img.prop("data") or b""
        h = img.child("hash@1") or img.child("hash-1")
        hv = h.prop("value").hex() if h and h.prop("value") else "-"
        ok = ""
        if h and h.prop("value") and cstr(h.prop("algo")) == "md5":
            ok = " OK" if hashlib.md5(data).hexdigest() == hv else " MISMATCH"
        print(f"  {img.name:18s} {cstr(img.prop('type')):8s} {len(data):9d} bytes  {cstr(img.prop('description'))}"
              f"  md5={hv}{ok}")
    confs = root.child("configurations")
    if confs:
        print(f"configurations (default {cstr(confs.prop('default'))}):")
        for c in confs.children:
            print(f"  {c.name:10s} fdt={cstr(c.prop('fdt'))} kernel={cstr(c.prop('kernel'))} "
                  f"ramdisk={cstr(c.prop('ramdisk'))} fpga={cstr(c.prop('fpga'))}  {cstr(c.prop('description'))}")


def set_image_data(root: Node, name: str, data: bytes) -> None:
    images = root.child("images")
    img = images.child(name) if images else None
    if img is None:
        raise SystemExit(f"image {name} not found")
    img.set_prop("data", data)
    h = img.child("hash@1") or img.child("hash-1")
    if h is not None and cstr(h.prop("algo")) == "md5":
        h.set_prop("value", hashlib.md5(data).digest())
    elif h is not None:
        print(f"warning: hash algo {cstr(h.prop('algo'))} not updated for {name}", file=sys.stderr)


def cmd_repack(args) -> None:
    itb, _ = load_image(args.file)
    root, header = parse_dtb(itb)
    if args.bit:
        bit = open(args.bit, "rb").read()
        if bit[:2] == b"\x00\x09":
            print(f"bitstream {args.bit}: Vivado .bit with header, {len(bit)} bytes")
        else:
            print(f"warning: {args.bit} does not start with a Vivado .bit header", file=sys.stderr)
        set_image_data(root, args.fpga_image, bit)
    if args.dtb:
        path, _, img = args.dtb.partition("=")
        set_image_data(root, img or "fdt@3", open(path, "rb").read())
    out = build_dtb(root, header)
    md5 = hashlib.md5(out).hexdigest()
    with open(args.output, "wb") as fh:
        fh.write(out)
        if not args.itb_only:
            fh.write(md5.encode() + b"\n")
    print(f"wrote {args.output}: FIT {len(out)} bytes, md5 {md5}")


def cmd_extract(args) -> None:
    itb, _ = load_image(args.file)
    root, _ = parse_dtb(itb)
    images = root.child("images")
    img = images.child(args.image) if images else None
    if img is None:
        raise SystemExit(f"image {args.image} not found")
    open(args.output, "wb").write(img.prop("data") or b"")
    print(f"wrote {args.output} ({len(img.prop('data') or b'')} bytes)")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("inspect"); p.add_argument("file"); p.set_defaults(fn=cmd_inspect)
    p = sub.add_parser("repack"); p.add_argument("file"); p.add_argument("--bit"); p.add_argument("--dtb")
    p.add_argument("--fpga-image", default="fpga@1"); p.add_argument("-o", "--output", required=True)
    p.add_argument("--itb-only", action="store_true", help="write a bare ITB (for DFU) instead of a .frm")
    p.set_defaults(fn=cmd_repack)
    p = sub.add_parser("extract"); p.add_argument("file"); p.add_argument("--image", required=True)
    p.add_argument("-o", "--output", required=True); p.set_defaults(fn=cmd_extract)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
