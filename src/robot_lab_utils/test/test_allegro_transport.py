"""The Allegro grasp an arm can set down (R5.8, 2026-12-23): allegro_transport."""
import json
from pathlib import Path

import pytest

from robot_lab_utils import allegro_bench, allegro_transport

MODELS = Path('/workspace/molar/robot_lab_runtime/external_assets/models/asset_allegro_fer')


def test_one_grasp_on_every_backend_and_the_thumb_flexes_last():
    stages = allegro_transport.GRASP_STAGES
    assert all(allegro_transport.grasp_stages(simulator) is stages for simulator in ('pybullet', 'isaac', 'mujoco'))
    assert len(allegro_transport.GRASP_SECONDS) == len(stages)
    # The thumb swings in unflexed, so that it does not sweep the block, and squeezes only once the fingers are down.
    assert stages[0]['joint_14_0'] == stages[0]['joint_15_0'] == 0. and set(stages[-1]) == {'joint_14_0', 'joint_15_0'}
    # Straight fingers: nothing reaches under the block.
    assert all(allegro_transport.GRASP['joint_%d_0' % i] == 0. for i in (2, 3, 6, 7, 10, 11))


def test_the_release_opens_every_grasp_joint_once():
    released = [name for stage in allegro_transport.RELEASE_STAGES for name in stage]
    assert sorted(released) == sorted(allegro_transport.GRASP)
    assert len(allegro_transport.RELEASE_STAGES) == len(allegro_transport.RELEASE_SECONDS) == len(allegro_transport.RELEASE_HOLD)
    assert not hasattr(allegro_transport, 'SIDE_EXIT')


def test_it_is_the_bench_hand_with_another_grasp():
    assert allegro_transport.HAND is allegro_bench.HAND
    assert allegro_transport.GRASP != allegro_bench.GRASP


@pytest.mark.skipif(not any(MODELS.glob('*/integration.json')), reason='asset_allegro_fer is not provisioned')
def test_the_grasp_is_within_the_provisioned_limits():
    newest = max(MODELS.glob('*/integration.json'), key=lambda path: path.stat().st_mtime)
    joints = json.loads(newest.read_text())['articulation']['joints']
    assert all(joints[n]['lower'] <= v <= joints[n]['upper'] for n, v in allegro_transport.GRASP.items())
