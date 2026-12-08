"""Pilot register scaling, invalid reads and phase-weighted SNR binning."""
from pathlib import Path
import sys
import time

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'host/udp'))
from benchmark_neural_llr import read_pilot_sample
from plot_bler_snr import summarize


class Receiver:
    def __init__(self, regs):
        self.regs = regs

    def reg_get_many(self, keys):
        assert keys == ['RX_OK', 'RX_BAD', 'RX_IDLE', 'RX_NOISE', 'RX_SIG', 'RX_NOISE']
        return self.regs


@pytest.mark.parametrize('noise,signal,check,previous,expected', [
    (2, 11, 2, 0, 10.0),
    (4, 3, 4, 0, -3.01029995664),
    (2, 11, 3, 0, None),
    (2, 11, 2, 3, None),
    (0, 11, 0, 0, None),
    (4, 2, 4, 0, None),
])
def test_pilot_read(noise, signal, check, previous, expected):
    sample, blocks = read_pilot_sample(Receiver([1, 1, 1, noise, signal, check]), previous, time.monotonic())
    assert blocks == 3
    if expected is None:
        assert sample['snr_db'] is None
    else:
        assert sample['snr_db'] == pytest.approx(expected)


def test_plot_bins_keep_zero_and_missing_distinct(tmp_path):
    path = tmp_path/'phases.csv'
    path.write_text('modulation,receiver_mode,mean_snr_db,bad_blocks,observed_blocks\n'
                    'QPSK,both_off,-0.3,2,10\nQPSK,both_off,-0.7,0,90\n'
                    'QPSK,both_off,1.0,0,100\nQPSK,both_off,,13,100\n')
    rows, missing = summarize(path, 1)
    assert missing == 1
    assert [(r['snr_bin_low_db'], r['mean_snr_db'], r['pooled_bler']) for r in rows] == [
        (-1, -0.5, .02), (1, 1, 0)]
