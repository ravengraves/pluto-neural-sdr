#!/usr/bin/env python3
"""tb_tdd post-check: attribute each instance's decoded byte stream (sim/build/tdd_rx<i>.txt, one 32-bit RX DMA word per
line, bytes little endian) to the peers' cyclic payloads (tdd_tx<j>.hex) by 78-byte segment matching, like
host/pluto_link_test.match_stream. TDD on one carrier: the nr (instance 0) receives every enabled ue's slots, each ue receives
only the nr's slot 0 (its RX mask; it hears the other ue on air, but its receiver is gated off there). PASS when every enabled
nr / ue pair has at least --min segments both ways and no ue decodes the other ue."""
import argparse
import zlib

SEG = 78


def load_rx(path, stage=None):
    out = bytearray()
    current = "initial"
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line.startswith("# "):
                current = line[2:]
                continue
            if stage and current != stage:
                continue
            if line and "x" not in line.lower():
                out += int(line, 16).to_bytes(4, "little")
    return bytes(out)


def load_tx(path):
    with open(path) as f:
        return bytes(int(l, 16) for l in f if l.strip())


def segments(got, ref):
    from payload_match import match_stream
    return match_stream(got, ref)[1] // SEG


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--prefix", default="sim/build/tdd")
    ap.add_argument("--en", default="1,1,1", help="enabled instances (nr, ue1, ue2)")
    ap.add_argument("--nr", type=int, choices=range(3), default=0, help="which instance is the NR in this interval")
    ap.add_argument("--stage", choices=["initial", "restored"], help="check a single live profile interval")
    ap.add_argument("--multicast", action="store_true", help="require each receiver to decode both foreign sources")
    ap.add_argument("--min", type=int, default=1)
    a = ap.parse_args()
    en = [int(x) for x in a.en.split(",")]
    tx = [load_tx(f"{a.prefix}_tx{j}.hex") for j in range(3)]
    ok = True
    if a.stage:
        print(f"Profile interval: {a.stage}")
    names = ["nr" if i == a.nr else f"ue{i}" for i in range(3)]
    for i in range(3):
        if not en[i]:
            continue
        got = load_rx(f"{a.prefix}_rx{i}.txt", a.stage)
        if a.multicast:
            start = got.find(b"KUD2")
            cells = [got[pos:pos+SEG] for pos in range(max(0, start), len(got)-SEG+1, SEG)]
            for cell in cells:
                sender = cell[72] - 16
                if (cell[:4] != b"KUD2" or not 0 <= sender < 3 or sender == i
                        or cell[73] != sender or zlib.crc32(cell[:74]) != int.from_bytes(cell[74:], "little")
                        or cell not in tx[sender]):
                    raise ValueError(f"receiver {i} spliced an addressed cell at a PHY block boundary")
            if start < 0 or not cells:
                raise ValueError(f"receiver {i} received no addressed cells")
        res = []
        for j in range(3):
            if j == i or not en[j]:
                continue
            n = segments(got, tx[j])
            res.append(f"{names[j]} {n}")
            if (a.multicast or i == a.nr or j == a.nr) and n < a.min:
                ok = False
            if not a.multicast and i != a.nr and j != a.nr and n != 0:            # a ue receives only the nr's slots
                ok = False
        print(f"{names[i]} decoded {len(got)} bytes; 78-byte segments matching each peer's payload: " + ", ".join(res))
    print("PASS tdd_check" if ok else "FAIL tdd_check")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
