"""Exact payload attribution independent of cyclic-DMA and code-block byte phase."""
SEG = 78
ANCHOR = 12


def match_stream(got: bytes, ref: bytes) -> tuple[int, int, int]:
    """Return first matching offset, complete-segment matched bytes, and inspected bytes.

    DMA may start the cyclic source at any byte offset when MODE is rearmed. Match
    short anchors at every source offset, extend exact cyclic runs, and count whole
    78-byte lengths within each run. A skip or a different peer ends a run; bytes
    on opposite sides of that boundary never form an attributed segment together.
    The reference is the transmitter's pseudo-random cyclic payload.
    """
    if len(got) < SEG or len(ref) < ANCHOR:
        return -1, 0, 0
    nref = len(ref)
    padded = ref + ref[:ANCHOR - 1]
    index = {padded[i:i + ANCHOR]: i for i in range(nref)}
    pos = 0
    first = -1
    matched = 0
    while pos + SEG <= len(got):
        offset = index.get(got[pos:pos + ANCHOR])
        if offset is None:
            pos += 1
            continue
        start = pos
        pos += ANCHOR
        while pos < len(got) and got[pos] == ref[(offset + pos - start) % nref]:
            pos += 1
        count = (pos - start) // SEG * SEG
        if count:
            if first < 0:
                first = start
            matched += count
    return first, matched, len(got) if first >= 0 else 0
