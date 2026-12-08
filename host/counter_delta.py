"""Measurement helpers for the FPGA's 32-bit monotonic session counters."""
def counter_delta(before, after):
    if not 0 <= before <= 0xffffffff or not 0 <= after <= 0xffffffff:
        raise ValueError('expected uint32 counter snapshots')
    if after < before and not (before >= 0xf0000000 and after <= 0x0fffffff):
        raise ValueError(f'counter decreased {before:#010x}->{after:#010x}; receiver session reset invalidates this measurement')
    return (after-before)&0xffffffff
