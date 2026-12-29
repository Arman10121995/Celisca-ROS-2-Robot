"""A hidden gait panel must not interrupt another robot's motion workflow."""
from types import SimpleNamespace

import pytest

from robot_lab_gui.gait_controls import GaitControls


@pytest.mark.parametrize('selected,closed,focused,stops',[
    (False,False,None,0),(True,False,None,1),
    (True,True,None,0),(True,False,object(),0)])
def test_focus_stop_is_owned_by_selected_gait(monkeypatch,selected,closed,focused,stops):
    calls=[]
    monkeypatch.setattr('robot_lab_gui.gait_controls.focused_widget',lambda _:focused)
    panel=SimpleNamespace(closed=closed,selected=lambda:selected,
        app=SimpleNamespace(_stop_drive=lambda **kw:calls.append(kw)))
    GaitControls.focus_check(panel)
    assert calls==[dict(keep_input_enabled=True)]*stops


@pytest.mark.parametrize('change', [
    {'ready': False}, {'enabled': True}, {'operator_id': 'other'},
    {'operator_fresh': False}, {'robot_id': 'other'}, {'motion_kind': 'serpentine'},
    {'terrain_stance': 'adjusting'}, {'terrain_observation': None},
    {'terrain_wall_age_s': None}, {'terrain_wall_age_s': .51}, {'terrain_enabled': False},
])
def test_foot_adjustment_is_bound_to_disarmed_live_robot(change):
    data = dict(robot_id='lab_centipede', operator_id='gui', operator_fresh=True,
                ready=True, control_allowed=True, enabled=False, terrain_enabled=True,
                terrain_stance='idle', terrain_observation={'feet': {}}, terrain_wall_age_s=.1)
    panel = SimpleNamespace(runtime=data, runtime_at=10., operator='gui', selected=lambda: True,
                            app=SimpleNamespace(robot_var=SimpleNamespace(get=lambda: 'lab_centipede')))
    assert GaitControls.can_adjust_feet(panel, 10.1)
    assert not GaitControls.can_adjust_feet(panel, 11.)
    data.update(change)
    assert not GaitControls.can_adjust_feet(panel, 10.1)
