"""Projected RGB-D geometry checks; no simulated mission success flags."""
import copy
import json
import math
from pathlib import Path
import runpy

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from robot_lab_utils.rgbd_boxes import (
    bindings, estimate_box, estimate_primitive, mesh_top_outline, workcell_intrinsics,
)
from robot_lab_utils.object_estimates import ObjectEstimates


def configuration():
    return dict(schema='robot_lab.rgbd_boxes.v1',boxes=[dict(object='cube',size_m=[.06,.04,.06],
        hsv_low=[5,100,50],hsv_high=[30,255,255],depth_noise_m=.001)])


def projected_face(yaw=.35):
    # Independent pinhole ray intersection with a known horizontal top face.
    width,height=640,480;k=np.array([[550.,0.,320.],[0.,550.,240.],[0.,0.,1.]])
    world=np.eye(4);world[:3,:3]=np.diag([1.,-1.,-1.]);world[:3,3]=[0.,0.,.8]
    y,x=np.mgrid[:height,:width];z=.8-.06
    points=np.stack(((x-320.)/550.*z,-(y-240.)/550.*z),axis=-1)
    local=(points-[.02,.01])@Rotation.from_euler('z',yaw).as_matrix()[:2,:2]
    inside=(np.abs(local[:,:,0])<=.03)&(np.abs(local[:,:,1])<=.02)
    rgb=np.full((height,width,3),80,dtype=np.uint8);rgb[inside]=[255,115,13]
    depth=np.full((height,width),2.);depth[inside]=z
    return rgb,depth,k,world


def test_color_depth_and_camera_transform_recover_unmarked_box_center_and_symmetric_yaw():
    rgb,depth,k,world=projected_face();binding=bindings(configuration())['cube']
    result=estimate_box(rgb,depth,k,[],world,binding)
    np.testing.assert_allclose(result['position'],[.02,.01,.03],atol=.002)
    yaw=Rotation.from_quat(np.array(result['orientation_wxyz'])[[1,2,3,0]]).as_euler('xyz')[2]
    assert abs(yaw-.35)<.03 and result['yaw_symmetry_order']==2
    assert result['position_std_bound_m']<.02 and result['pose_reference']=='collision_box_center'


def overhead_cube(yaw, centre):
    # The arm lab's 320x240 overhead camera, 0.61 m above the top of a 4 cm cube.
    k = np.array([[221.77, 0., 160.], [0., 221.77, 120.], [0., 0., 1.]])
    world = np.eye(4)
    world[:3, :3] = np.diag([1., -1., -1.])
    world[:3, 3] = [0., 0., .65]
    y, x = np.mgrid[:240, :320]
    points = np.stack(((x - 160.) / 221.77 * .61, -(y - 120.) / 221.77 * .61), axis=-1)
    local = (points - centre) @ Rotation.from_euler('z', yaw).as_matrix()[:2, :2]
    inside = np.abs(local).max(axis=-1) <= .02
    rgb = np.full((240, 320, 3), 80, dtype=np.uint8)
    rgb[inside] = [255, 115, 13]
    return rgb, np.where(inside, .61, .65), k, world


def test_heading_of_a_small_square_top_does_not_snap_to_the_pixel_grid():
    config = configuration()
    config['boxes'][0]['size_m'] = [.04, .04, .04]
    binding = bindings(config)['cube']
    rng = np.random.default_rng(7)
    errors = []
    for _ in range(60):
        yaw, centre = rng.uniform(-math.pi / 4, math.pi / 4), rng.uniform(-.1, .1, 2)
        rgb, depth, k, world = overhead_cube(yaw, centre)
        result = estimate_box(rgb, depth, k, [], world, binding)
        np.testing.assert_allclose(result['position'], [*centre, .02], atol=.004)
        assert result['yaw_symmetry_order'] == 4
        measured = 2 * math.atan2(result['orientation_wxyz'][3], result['orientation_wxyz'][0])
        errors.append(abs((measured - yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4))
    # The rectangle around the outer pixels was almost 8 degrees off on such images.
    assert math.degrees(max(errors)) < 3. and math.degrees(np.mean(errors)) < .5


def test_offline_replay_reuses_depth_and_allows_only_a_color_change(tmp_path):
    replay = runpy.run_path(str(Path(__file__).resolve().parents[3] / 'scripts/replay_pick_place_rgbd.py'))['replay']
    rgb, depth, k, world = projected_face()
    binding = bindings(configuration())['cube']
    binding['hsv_low'] = [25, 100, 50]
    archive = tmp_path / 'look.npz'
    np.savez_compressed(archive, rgb=rgb, depth=depth, k=k, distortion=[], world_from_camera=world,
                        binding=json.dumps(binding))
    with pytest.raises(ValueError, match='configured color'):
        replay(archive)
    targets = tmp_path / 'targets.yaml'
    targets.write_text(json.dumps(configuration()))
    np.testing.assert_allclose(replay(archive, targets)['position'], [.02, .01, .03], atol=.002)
    changed = configuration()
    changed['boxes'][0]['size_m'][1] = .05
    targets.write_text(json.dumps(changed))
    with pytest.raises(ValueError, match='original object geometry'):
        replay(archive, targets)


@pytest.mark.parametrize('case',['missing_depth','wrong_size','two_objects','no_color','occluded','hole'])
def test_missing_ambiguous_or_incomplete_objects_are_refused(case):
    rgb,depth,k,world=projected_face(0.);binding=bindings(configuration())['cube']
    if case=='missing_depth':depth[:]=np.nan
    elif case=='wrong_size':binding['size_m']=[.02,.02,.06]
    elif case=='two_objects':
        rgb[:,150:240]=np.roll(rgb,-150,axis=1)[:,150:240]
    elif case=='no_color':rgb[:]=80
    elif case=='occluded':rgb[:,320:]=80
    elif case=='hole':
        colored=rgb[:,:,0]>200;y,x=np.nonzero(colored)
        rgb[y.min()+3:y.max()-2,x.min()+3:x.max()-2]=80
    with pytest.raises(ValueError):estimate_box(rgb,depth,k,[],world,binding)


def test_binding_rejects_duplicate_names_bad_color_and_nonfinite_dimensions():
    for key,value in [('size_m',[math.nan,.03,.03]),('hsv_high',[200,255,255]),('depth_noise_m',.1)]:
        doc=configuration();doc['boxes'][0][key]=value
        with pytest.raises(ValueError):bindings(doc)
    doc=configuration();doc['boxes']*=2
    with pytest.raises(ValueError):bindings(doc)
    doc=configuration();other=copy.deepcopy(doc['boxes'][0]);other['object']='other';doc['boxes'].append(other)
    with pytest.raises(ValueError,match='overlap'):bindings(doc)


def test_upright_cylinder_uses_its_lid_centre_and_rejects_partial_view():
    doc = dict(schema='robot_lab.rgbd_primitives.v1', objects=[dict(
        configuration()['boxes'][0], object='can', shape='cylinder', size_m=[.04,.04,.15])])
    with pytest.raises(ValueError):
        bindings(doc)
    binding = bindings(doc, allow_primitives=True)['can']
    rgb, depth, k, world = projected_face()
    rgb.fill(80)
    depth.fill(2.)
    y, x = np.indices(depth.shape)
    z = world[2,3] - .15
    lid = (((x-k[0,2])*z/k[0,0]-.025)**2 + (-(y-k[1,2])*z/k[1,1]-.01)**2) <= .02**2
    rgb[lid] = [255,115,13]
    depth[lid] = z

    result = estimate_primitive(rgb, depth, k, [], world, binding)
    np.testing.assert_allclose(result['position'], [.025,.01,.075], atol=.002)
    assert result['orientation_wxyz'] == [1.,0.,0.,0.]
    assert result['yaw_symmetry_order'] is None and result['pose_reference'] == 'collision_cylinder_center'

    rgb[:, 343:] = 80
    with pytest.raises(ValueError):
        estimate_primitive(rgb, depth, k, [], world, binding)


def test_a_held_object_may_leave_the_image_but_its_top_face_may_not():
    # A wrist camera over a held block: the block runs past the bottom edge.
    rgb, depth, k, world = projected_face(0.)
    binding = bindings(configuration())['cube']
    colored = np.nonzero(rgb[:, :, 0] > 200)
    rows = colored[0].max()
    rgb[rows:, colored[1].min():colored[1].max() + 1] = [255, 115, 13]
    depth[rows:, colored[1].min():colored[1].max() + 1] = 1.2   # the side, farther down
    with pytest.raises(ValueError, match='clipped'):
        estimate_primitive(rgb, depth, k, [], world, binding)
    result = estimate_primitive(rgb, depth, k, [], world, binding, held=True)
    np.testing.assert_allclose(result['position'], [.02, .01, .03], atol=.002)
    # The top face itself cut by the image edge: crop the rows above its middle.
    cut = (colored[0].min() + rows) // 2
    k = k.copy()
    k[1, 2] -= cut
    with pytest.raises(ValueError, match='Top face clipped'):
        estimate_primitive(rgb[cut:], depth[cut:], k, [], world, binding, held=True)


def test_a_held_top_face_cut_by_a_nearer_finger_is_anchored_at_its_open_edge():
    # The top face spans world x -0.01..0.05 at z 0.06; a finger nearer the camera hides x > 0.04.
    rgb, depth, k, world = projected_face(0.)
    binding = bindings(configuration())['cube']
    columns = np.arange(rgb.shape[1])
    finger = (columns - 320.) / 550. * .74 > .04
    face = rgb[:, :, 0] > 200
    rgb[face & finger] = 80
    depth[face & finger] = .70
    with pytest.raises(ValueError, match='does not match'):
        estimate_primitive(rgb, depth, k, [], world, binding)
    result = estimate_primitive(rgb, depth, k, [], world, binding, held=True)
    np.testing.assert_allclose(result['position'], [.02, .01, .03], atol=.002)
    assert result['hidden_top_edge_m'] == pytest.approx(.01, abs=.002)
    # The same short face with nothing in front of it is not completed.
    depth[face & finger] = 2.
    with pytest.raises(ValueError, match='does not match'):
        estimate_primitive(rgb, depth, k, [], world, binding, held=True)


def test_rgbd_cache_cannot_replace_marker_targets_or_override_identity_and_reference():
    identity=dict(plant_id='p',source_sha256='s',scene_id='w');rgb,depth,k,world=projected_face()
    target=estimate_box(rgb,depth,k,[],world,bindings(configuration())['cube']);target['observation_id']='rgb/depth'
    message=dict(schema='robot_lab.object_estimates.v1',**identity,frame='native_world',pose_source='rgbd_box_top',stamp_s=10.,targets={'cube':target})
    rgbd=ObjectEstimates('rgbd_box_top');rgbd.receive(message,identity,10.)
    assert rgbd.get('cube',identity,10.1)['object']=='cube'
    with pytest.raises(ValueError):ObjectEstimates().receive(message,identity,10.)
    invalid=copy.deepcopy(message);invalid['targets']['cube']['pose_reference']='body_origin'
    with pytest.raises(ValueError):rgbd.receive(invalid,identity,10.)
    with pytest.raises(ValueError):rgbd.get('cube',dict(identity,plant_id='other'),10.)


def test_stepped_object_pose_uses_foot_for_yaw_and_post_for_model_origin():
    rgb, depth, k, world = projected_face(.35)
    # A red-orange 20 mm diameter post with its lid 40 mm above the foot.
    y, x = np.indices(depth.shape)
    lid = ((x - 320) * .70 / 550 - .02)**2 + (-(y - 240) * .70 / 550 - .01)**2 <= .01**2
    depth[lid] = .70
    target = dict(bindings(configuration())['cube'], shape='cylinder', size_m=[.02, .02, .04],
                  foot_collision='base', foot_size_m=[.06, .04, .02], foot_top_z_m=.01, post_center_z_m=.03)
    result = estimate_primitive(rgb, depth, k, [], world, target)
    np.testing.assert_allclose(result['position'], [.02, .01, .05], atol=.002)
    yaw = Rotation.from_quat(np.roll(result['orientation_wxyz'], -1)).as_euler('xyz')[2]
    assert abs(yaw - .35) < .03 and result['yaw_symmetry_order'] == 2
    assert result['pose_reference'] == 'compound_model_origin'
    with pytest.raises(ValueError, match='rectangular foot'):
        estimate_primitive(rgb, depth, k, [], world, dict(target, foot_top_z_m=-.01))
    with pytest.raises(ValueError, match='rectangle'):
        estimate_primitive(rgb, depth, k, [], world, dict(target, foot_size_m=[.08, .04, .02]))


def test_fortress_workcell_corrects_only_the_reported_pixel_corner_once():
    k = np.array([[221.765, 0, 160], [0, 221.765, 120], [0, 0, 1]])
    corrected = workcell_intrinsics(k, 320, 240, 'gazebo')
    np.testing.assert_equal(corrected[:2, 2], [159.5, 119.5])
    np.testing.assert_equal(k[:2, 2], [160, 120])
    np.testing.assert_equal(workcell_intrinsics(corrected, 320, 240, 'gazebo'), corrected)
    np.testing.assert_equal(workcell_intrinsics(k, 320, 240, 'pybullet'), k)


def test_stepped_foot_allows_inward_pixel_quantization_at_workcell_resolution():
    # Reproduce the 320 x 240 optical frame. The 68 mm side projects to
    # just under 24 pixels and its two extreme pixel centers span only 22.
    k = np.array([[221.765, 0, 160], [0, 221.765, 119], [0, 0, 1]])
    world = np.diag([1., -1., -1., 1.])
    world[2, 3] = .95
    y, x = np.indices((240, 320))
    x, y = (x - 160) / k[0, 0], (y - 119) / k[1, 1]
    foot = (abs(x * .63) < .034) & (abs(y * .63) < .0305)
    lid = np.hypot(x, y) * .563 < .020
    rgb = np.zeros((240, 320, 3), dtype=np.uint8)
    rgb[foot] = [255, 115, 13]
    depth = np.where(lid, .563, np.where(foot, .63, 2.))
    target = dict(bindings(configuration())['cube'], shape='cylinder', size_m=[.04, .04, .068],
                  foot_collision='foot', foot_size_m=[.068, .061, .02], foot_top_z_m=-.002, post_center_z_m=.031)
    result = estimate_primitive(rgb, depth, k, [], world, target)
    np.testing.assert_allclose(result['position'], [0, 0, .322], atol=.001)
    corners = [(a * u, b * v, .01) for a in (-1, 1) for b in (-1, 1)
               for u, v in ((.034, .0205), (.024, .0305))]
    octagon = dict(target, foot_outline_m=mesh_top_outline(corners, target['foot_size_m']))
    with pytest.raises(ValueError, match='mesh outline'):
        estimate_primitive(rgb, depth, k, [], world, octagon)
    chamfered = rgb.copy()
    chamfered[(abs(x) + abs(y)) * .63 > .0545] = 0
    result = estimate_primitive(chamfered, depth, k, [], world, octagon)
    assert result['yaw_symmetry_order'] == 2
    np.testing.assert_allclose(result['position'], [0, 0, .322], atol=.001)
    white = chamfered.copy()
    white[(white[:, :, 0] > 0) & ~lid] = 255
    white[5:40, 5:40] = 255  # separate bright object must not enter the fit
    with pytest.raises(ValueError, match='mesh rim'):
        estimate_primitive(white, depth, k, [], world, octagon)
    fortress = dict(octagon, white_foot=True)
    observed = estimate_primitive(white, depth, k, [], world, fortress)
    np.testing.assert_allclose(observed['position'], result['position'])
    white[5:35, 5:35] = [255, 115, 13]
    with pytest.raises(ValueError, match='exactly one'):
        estimate_primitive(white, depth, k, [], world, fortress)
    with pytest.raises(ValueError, match='symmetric'):
        mesh_top_outline(corners[:-1], target['foot_size_m'])
    rgb[:, abs(x[0]) > .029 / .63] = 0
    with pytest.raises(ValueError):
        estimate_primitive(rgb, depth, k, [], world, target)
