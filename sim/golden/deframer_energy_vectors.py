"""Write two CRC-valid e20 codewords as packed 16-QAM soft inputs."""
import sys
from pathlib import Path

from tx_chain_golden import nr_ldpc, segment_bits


def write_vectors(path):
    with path.open('w') as output:
        for start in (0, 78):
            info = segment_bits(bytes(range(start, start + 78)))
            bits = nr_ldpc.encode(info, 2, 64)[:1280]
            for index in range(0, len(bits), 4):
                llrs = [(-12 if bit else 12) & 63 for bit in bits[index:index + 4]]
                word = sum(value << (6 * lane) for lane, value in enumerate(llrs))
                print(f'{word:06x}', file=output)


if __name__ == '__main__':
    write_vectors(Path(sys.argv[1]))
