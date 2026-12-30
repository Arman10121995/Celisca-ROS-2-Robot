"""Optional walking releases must not break installation of existing robots."""
import sys
from pathlib import Path

import pytest
sys.path.insert(0, str(Path(__file__).resolve().parent))
import provision_lab_locomotion as lab


def test_absent_optional_policy_preserves_default_and_refuses_explicit(tmp_path):
    assert lab.selected_robots('all', tmp_path) == list(lab.ROBOTS)
    with pytest.raises(ValueError, match='No complete walking policy'):
        lab.selected_robots('valkyrie', tmp_path)


def test_partial_release_fails_before_batch_writes(tmp_path):
    directory = tmp_path / lab.URDF_ROBOTS['valkyrie']['policy']
    directory.mkdir()
    with pytest.raises(ValueError, match='policy.onnx'):
        lab.selected_robots('all', tmp_path)
    for name in ('source.json', 'config.yaml', 'base.yaml', 'policy.onnx'):
        (directory / name).touch()
    assert lab.selected_robots('all', tmp_path) == [*lab.ROBOTS, 'valkyrie']
    assert lab.selected_robots('valkyrie', tmp_path) == ['valkyrie']
