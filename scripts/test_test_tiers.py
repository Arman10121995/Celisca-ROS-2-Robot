"""Every test file of the workspace belongs to a tier that CI runs."""
from collections import Counter
from pathlib import Path
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[1]

# Files that no tier can run yet, each with the reason.
PENDING = {
    'src/robot_lab_maps/test/test_mjcf_worlds.py': 'the worlds still name this host until they are regenerated',
}


def _tiers():
    listing = subprocess.run(['bash', 'scripts/test_tiers.sh', '--list'], cwd=ROOT,
                             check=True, capture_output=True, text=True).stdout
    tiers = {}
    for line in listing.splitlines():
        if line.startswith('  '):
            tiers[name].append(line.strip())
        else:
            name = line.rstrip(':')
            tiers[name] = []
    return tiers


def _test_files():
    listing = subprocess.run(['git', 'ls-files', '-co', '--exclude-standard', '*test_*.py'], cwd=ROOT,
                             capture_output=True, text=True)
    if listing.returncode:
        pytest.skip('not a git checkout')
    return {path for path in listing.stdout.splitlines()
            if Path(path).name.startswith('test_') and (ROOT / path).is_file()
            and '/_upstream/' not in path and not path.startswith('docs/status/evidence/')}


def test_every_test_file_is_in_a_tier():
    listed = {entry.partition('::')[0] for entries in _tiers().values() for entry in entries}
    assert sorted(_test_files() - listed - set(PENDING)) == []
    assert sorted(set(PENDING) & listed) == []


def test_every_listed_file_exists_once_per_tier():
    for name, entries in _tiers().items():
        assert [entry for entry in entries if not (ROOT / entry.partition('::')[0]).is_file()] == [], name
        assert [entry for entry, count in Counter(entries).items() if count > 1] == [], name


def test_files_of_one_tier_have_different_names():
    """Two modules of the same name cannot be imported in one pytest run."""
    for name, entries in _tiers().items():
        names = Counter(Path(path).name for path in {entry.partition('::')[0] for entry in entries})
        assert [file for file, count in names.items() if count > 1] == [], name
