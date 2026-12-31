"""Partial cleaning reports must never signal a completed trial."""
import json
from pathlib import Path
import runpy

import pytest


def test_snapshot_is_partial_and_invalid_measurements_preserve_previous(tmp_path):
    writer = runpy.run_path(str(Path(__file__).with_name('vacuum_progress.py')))['write_progress']
    path = tmp_path / 'job.json.progress.json'
    status = dict(job={'id': 'job1'}, coverage_pct=23.5, result='completed', passed=True)
    writer(path, status, 123.)
    first = path.read_text()
    assert json.loads(first) == dict(partial=True, sim_s=123., job_id='job1', coverage_pct=23.5)
    with pytest.raises(ValueError):
        writer(path, dict(status, coverage_pct=float('nan')), 130.)
    assert path.read_text() == first
    assert not (tmp_path / 'job.json').exists()
