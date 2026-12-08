"""Exercise the training database plan without connecting to a radio."""
from collections import defaultdict
import csv
import json
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]


def test_balanced_random_plan_with_appended_result_batches(tmp_path):
    with (ROOT / 'docs/results.csv').open() as f:
        reader = csv.DictReader(f)
        rows = list(reader)
    gains = tmp_path / 'gains.csv'
    with gains.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows * 2)
    out = tmp_path / 'database'
    cmd = [sys.executable, str(ROOT / 'host/record_training_database.py'),
           '--a-ip', 'mock-a', '--b-ip', 'mock-b', '--gains-csv', str(gains),
           '--data', str(out), '--plan-only']
    subprocess.run(cmd, check=True)
    path = out / 'capture_plan.json'
    plan = json.loads(path.read_text())
    assert len(plan) == len({p['seed'] for p in plan}) == 216
    strata = defaultdict(list)
    for p in plan:
        strata[p['session'], p['mod'], p['tx_gain'], p['correction']].append(p['split'])
    assert all(sorted(splits) == ['test', 'train', 'val'] for splits in strata.values())
    assert {p['correction'] for p in plan} == {'off', 'plane', 'decoder', 'full'}
    assert {(p['nr'], p['ue']) for p in plan} == {('A', 'B'), ('B', 'A')}
    subprocess.run(cmd, check=True)
    assert json.loads(path.read_text()) == plan
    assert subprocess.run(cmd + ['--seed', '12345'], capture_output=True).returncode != 0
    assert json.loads(path.read_text()) == plan
