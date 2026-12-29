"""Contract tests; fixtures are not robot mission evidence."""
import hashlib
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from robot_lab_benchmark.extension_contract import SCHEMA, RESULT_SCHEMA, CONTRACTS, endpoint_ok
from robot_lab_benchmark.workload_contract import validate_workload, read_result
from robot_lab_benchmark.concurrent_runner import RunSpec


def specification(**values):
    return validate_workload(dict(schema=SCHEMA,workflow='gait',task='navigation',
        truth_coordinates='selected_world',goals=[[1,2,0]],**values))


@pytest.mark.parametrize('values',[
    dict(workflow='unknown',task='navigation'),dict(workflow='marine',task='formation'),
    dict(workflow='gait',task='navigation',goals=[]),
    dict(workflow='gait',task='mapping',distance_m=float('nan')),
    dict(workflow='aerial_swarm',task='formation',timeout_s=10000),
])
def test_invalid_tasks_rejected(values):
    with pytest.raises(ValueError):validate_workload(dict(schema=SCHEMA,truth_coordinates='selected_world',**values))


def test_physical_motion_and_heading_are_part_of_success():
    c=CONTRACTS['gait']
    assert endpoint_ok([1,2,0],[1,2,0],.01,.01,c)
    assert not endpoint_ok([1.2,2,0],[1,2,0],.01,.01,c)
    assert not endpoint_ok([1,2,.2],[1,2,0],.01,.01,c)
    assert not endpoint_ok([1,2,0],[1,2,0],.1,.01,c)
    assert not endpoint_ok([1,2,0],[1,2,0],None,.01,c)


def test_native_launch_must_match_workload():
    RunSpec(command=['ros2','launch','robot_lab_bringup','simulated_robot.launch.py','mode:=gait','gait_task:=nav'],workload=specification()).validate()
    with pytest.raises(ValueError):RunSpec(command=['ros2','launch','robot_lab_bringup','gait_simulator.launch.py','task:=slam'],workload=specification()).validate()


def test_result_requires_source_identity_settling_and_release(tmp_path):
    spec=specification()
    (tmp_path/'workload.json').write_text(json.dumps(spec));(tmp_path/'extension-trace.jsonl').write_text('{}\n')
    from robot_lab_benchmark import extension_workload
    sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    result=dict(schema=RESULT_SCHEMA,workflow='gait',task='navigation',session_id='session',run_id='run',
        ros_domain_id=20,success=True,control_released=True,truth_samples=dict(body=5),goal_contract=CONTRACTS['gait'],
        measurements=[dict(requested=[1,2,0],physical_pose=[1,2,0],linear_m_s=.01,angular_rad_s=.01,
                           settled_sim_s=1.2,native_terminal=True,nav2_status=4)],
        producer_sha256=sha(Path(extension_workload.__file__)),workload_sha256=sha(tmp_path/'workload.json'),
        trace_sha256=sha(tmp_path/'extension-trace.jsonl'))
    path=tmp_path/'extension-mission-result.json'
    path.write_text(json.dumps(result));assert read_result(tmp_path,'run',20,spec)[1] is None
    for key,value in [('control_released',False),('producer_sha256','bad')]:
        path.write_text(json.dumps(dict(result,**{key:value})));assert read_result(tmp_path,'run',20,spec)[0] is None
    result['measurements'][0]['physical_pose']=[3,4,0]
    path.write_text(json.dumps(result));assert read_result(tmp_path,'run',20,spec)[0] is None


def test_terrain_mode_is_a_boolean_for_gaits_only():
    assert specification(terrain=True)['terrain'] is True
    assert 'terrain' not in specification()
    with pytest.raises(ValueError,match='Terrain adaptation'):specification(terrain=1)
    with pytest.raises(ValueError,match='Terrain adaptation'):
        validate_workload(dict(schema=SCHEMA,workflow='marine',task='mapping',truth_coordinates='selected_world',
            distance_m=2.,terrain=True))


def terrain_workload(**runtime):
    import time
    from types import SimpleNamespace
    from robot_lab_benchmark.extension_workload import ExtensionWorkload
    sent=[];now=time.monotonic()
    node=SimpleNamespace(workflow='gait',task='navigation',spec=specification(terrain=True),phase='waiting',phase_at=0.,
        aux=None,sent=sent,interrupted=False,complete=False,started=now,state_at=now,hb_at=now+60.,operator='test',
        owned=False,counts=dict(body=5),truth=dict(body=dict(at=now)),runtime=dict(dict(ready=True,operator_id='test',enabled=False,reason='',terrain_enabled=False,terrain_wall_age_s=.1,
            sim_time=2.,support_fraction=1.),**runtime))
    node.send=lambda op,**values:sent.append((op,values))
    node.transition=lambda phase:setattr(node,'phase',phase)
    node.fail=lambda reason:(setattr(node,'phase','failed'),setattr(node,'failure',reason))
    node.navigation_tick=node.mapping_tick=lambda:None
    node.tick=lambda:ExtensionWorkload.tick(node)
    return node


def test_terrain_mode_is_set_before_arm():
    node=terrain_workload(terrain_wall_age_s=None)
    node.tick();assert node.phase=='waiting' and not node.sent
    node.runtime['terrain_wall_age_s']=.1
    node.tick();assert node.sent==[('terrain',dict(enabled=True))]
    node.phase_at=node.started
    node.tick();assert node.phase=='terrain' and len(node.sent)==1
    node.runtime['terrain_enabled']=True
    node.tick();assert node.sent[-1]==('arm',{}) and node.phase=='arming'
    node.runtime['reason']='Rejected: relief above the limit'
    node.tick();assert node.phase=='failed' and 'relief above the limit' in node.failure


@pytest.mark.parametrize('settling',[dict(sim_time=.18),dict(support_fraction=.33),dict(support_fraction=None)])
def test_terrain_gait_settles_on_its_feet_before_arm(settling):
    node=terrain_workload(**settling)
    node.tick();assert node.phase=='waiting' and not node.sent
    node.runtime.update(sim_time=2.,support_fraction=1.)
    node.tick();assert node.phase=='terrain'


def test_mapping_ends_when_the_terrain_gait_stops_itself():
    node=terrain_workload(enabled=True);node.task='mapping';node.phase='acquiring'
    node.tick();assert node.phase=='acquiring'
    node.runtime.update(enabled=False,reason='Observed relief/step exceeds source gait reach envelope')
    node.tick();assert node.phase=='failed' and 'reach envelope' in node.failure


def test_unloaded_feet_request_stationary_stance_before_arm():
    node = terrain_workload(sim_time=3.1, support_fraction=.25)
    node.tick()
    node.runtime.update(terrain_enabled=True)
    node.tick()
    assert node.sent == [('terrain', {'enabled': True}), ('seat_feet', {})]
    node.phase_at = node.started
    node.runtime.update(terrain_stance='adjusting', support_fraction=.75)
    node.tick()
    assert node.phase == 'seating_feet' and len(node.sent) == 2
    node.runtime.update(terrain_stance='settled', support_fraction=.49)
    node.tick()
    assert len(node.sent) == 2
    node.runtime.update(support_fraction=.5)
    node.tick()
    assert node.phase == 'arming' and node.sent[-1] == ('arm', {})


def test_failed_stance_does_not_arm():
    node = terrain_workload(terrain_enabled=True, terrain_stance='stopped', reason='Body contact')
    node.phase = 'seating_feet'
    node.tick()
    assert node.phase == 'failed' and node.failure == 'Body contact' and not node.sent
