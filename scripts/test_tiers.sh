#!/usr/bin/env bash
# Tiered Robot Lab test runner (R1.2).
#
# Usage:
#   scripts/test_tiers.sh [fast|integration|physics|all]   # default: fast
#   scripts/test_tiers.sh --list
#
# Tiers:
#   fast         Unit / numerical / config checks. No ROS graph, no
#                subprocesses, no real physics. Runs on plain Python.
#   integration  ROS-tooling tests: xacro expansion of every robot profile,
#                launch-contract and qualification suites. Requires a
#                sourced ROS 2 environment (skips with a note if ros2 is
#                unavailable).
#   physics      Optional physics engines (PyBullet/MuJoCo/Isaac) executed
#                headless. Engines that are not installed produce explicit
#                skips, never failures.
#   all          Everything above.
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"

export PYTHONPATH="src/robot_lab/robot_lab_registry:src/robot_lab_algorithms:src/robot_lab/robot_lab_benchmark:src/robot_lab_adapter:src/robot_lab_utils:src/robot_lab_gui:src/robot_lab_vacuum_cleaning:src/robot_lab_pybullet/python:src/robot_lab_mujoco/python:src/robot_lab_isaac/python:${PYTHONPATH:-}"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
PYTEST=(python3 -m pytest -q -p no:anyio)

REG_TEST="src/robot_lab/robot_lab_registry/test"
ADP_TEST="src/robot_lab_adapter/test"
BRG_TEST="src/robot_lab_bringup/test"
MAP_TEST="src/robot_lab_maps/test"
GUI_TEST="src/robot_lab_gui/test"

FAST_TESTS=(
  "src/robot_lab_utils/test/test_rgbd_boxes.py"
  "$GUI_TEST/test_gait_focus_scope.py"
  "src/robot_lab_utils/test/test_guarded_sequence.py"
  "src/robot_lab_utils/test/test_fiducial_objects.py"
  "src/robot_lab_utils/test/test_car_parking_clearance.py"
  "$GUI_TEST/test_mobile_reach_orientation.py"
  "$BRG_TEST/test_support_placement.py"
  "$BRG_TEST/test_bounded_control_planner.py"
  "$BRG_TEST/test_grasp_candidates.py"
  "$BRG_TEST/test_native_hand_force.py"
  "$BRG_TEST/test_footprint_receipts.py"
  "$BRG_TEST/test_mobile_manipulation_scene.py"
  "$BRG_TEST/test_object_custody.py"
  "$BRG_TEST/test_mobile_task_and_takeoff.py"
  "scripts/test_asset_staging.py"
  "scripts/test_support_evidence.py"
  "scripts/test_check_documented_commands.py"
  "scripts/test_check_doc_links.py"
  "scripts/test_provision_lab_locomotion.py"
  "scripts/test_vacuum_progress.py"
  "scripts/test_xwd_capture.py"
  "scripts/test_nav_clock_window.py"
  "scripts/test_observe_fetch_localization.py"
  "src/robot_lab/robot_lab_benchmark/test/test_replay_manifest.py"
  "src/robot_lab_vacuum_cleaning/test/test_camera_observations.py"
  "src/robot_lab_vacuum_cleaning/test/test_detector_assets.py"
  "src/robot_lab_vacuum_cleaning/test/test_object_clearance.py"
  "$REG_TEST/test_p5_algorithm_breadth.py"
  "src/robot_lab_algorithms/test/test_r7_simple_verification.py"
  "$REG_TEST/test_p6_benchmarking.py"
  "$REG_TEST/test_registry.py"
  "$REG_TEST/test_p3_6_safety_limits.py"
  "$REG_TEST"/test_p4_*.py
  "$REG_TEST/test_bumperbot_qualification.py"
  "$REG_TEST/test_r3_2_composition_compatibility.py"
  "$ADP_TEST/test_adapter.py"
  "$ADP_TEST/test_launch_fragments.py"
  "$ADP_TEST/test_selectors.py"
  "$ADP_TEST/test_namespaces.py"
  "$ADP_TEST/test_r3_3_resolver_executor.py"
  "$ADP_TEST/test_px4_frames.py"
  "$ADP_TEST/test_r5_2_go2_locomotion.py"
  "$ADP_TEST/test_r5_2_go2_velocity_policy.py"
  "$ADP_TEST/test_r5_2_go2_recovery_policy.py"
  "$ADP_TEST/test_r5_2_go2_reverse_sweep.py"
  "$ADP_TEST/test_r5_2_go2_tuck_entry.py"
  "$ADP_TEST/test_r5_2_go2_tuck_forces.py"
  "$ADP_TEST/test_r5_2_go2_entry_phase.py"
  "$ADP_TEST/test_r5_2_go2_support_attribution.py"
  "$ADP_TEST/test_r5_2_legged_policy.py"
  "$ADP_TEST/test_legged_training.py"
  "$ADP_TEST/test_bhl_training.py"
  "$ADP_TEST/test_legged_get_up_stairs.py"
  "$BRG_TEST/test_sim_profiles.py"
  "$BRG_TEST/test_installed_extensions.py"
  "$BRG_TEST/test_asset_groups.py"
  "$BRG_TEST/test_robot_taxonomy.py"
  "$BRG_TEST/test_asset_preview.py"
  "$BRG_TEST/test_asset_runtime_support.py"
  "$BRG_TEST/test_gazebo_physics_world.py"
  "$BRG_TEST/test_vacuum_sensors.py"
  "$BRG_TEST/test_occupancy_slice.py"
  "$BRG_TEST/test_external_world_repairs.py"
  "$BRG_TEST/test_skid_steer.py"
  "$BRG_TEST/test_arm_trajectory.py"
  "$BRG_TEST/test_urdf_springs.py"
  "$BRG_TEST/test_sensor_config.py"
  "$BRG_TEST/test_drive_kinematics.py"
  "src/robot_lab_utils/test/test_car_alignment.py"
  "$BRG_TEST/test_driven_assembly_hold.py"
  "$BRG_TEST/test_px4_sitl_model.py"
  "$BRG_TEST/test_mode_capability.py"
  "$BRG_TEST/test_mujoco_realtime_factor.py"
  "$BRG_TEST/test_nav_goals.py"
  "$BRG_TEST/test_fleet_energy.py"
  "$BRG_TEST/test_fleet_transport.py"
  "$BRG_TEST/test_auv_routes.py"
  "$BRG_TEST/test_fleet_facility_graph.py"
  "$BRG_TEST/test_sdf_heightfield.py"
  "$BRG_TEST/test_wheel_navigation_contract.py"
  "$GUI_TEST/test_drive_control.py"
  "$GUI_TEST/test_architecture_model.py"
  "src/robot_lab_utils/test/test_aerial_tracking.py"
  "src/robot_lab_utils/test/test_real_world_import.py"
  "src/robot_lab_utils/test/test_terrain_generator.py"
  "src/robot_lab_utils/test/test_stretch_source.py"
  "src/robot_lab_utils/test/test_fleet_zones.py"
  "src/robot_lab_utils/test/test_fleet_energy_calibration.py"
  "src/robot_lab_utils/test/test_flipper_terrain_policy.py"
  "src/robot_lab_utils/test/test_gait_recovery.py"
  "src/robot_lab_utils/test/test_display_reasons.py"
  "src/robot_lab_utils/test/test_sensor_fault_relay.py"
  "src/robot_lab_utils/test/test_map_registration.py"
  "src/robot_lab_utils/test/test_external_source_licenses.py"
  "src/robot_lab_utils/test/test_algorithm_method_records.py"
  "src/robot_lab_utils/test/test_robot_asset_audit.py"
  "src/robot_lab_utils/test/test_world_fixture_review.py"
)

INTEGRATION_TESTS=(
  "$BRG_TEST/test_rgbd_transport.py"
  "$BRG_TEST/test_pick_place_nav2.py"
  "$BRG_TEST/test_fiducial_transport.py"
  "$GUI_TEST/test_car_parking_controls.py"
  "$GUI_TEST/test_experiment_queue_manifest.py"
  "$GUI_TEST/test_side_grasp_controls.py"
  "$BRG_TEST/test_sensor_fault_launch.py"
  "src/robot_lab_utils/test/test_car_parking.py"
  "src/robot_lab_utils/test/test_fleet_contact_conflict.py"
  "src/robot_lab_utils/test/test_swarm_distributed.py"
  "$BRG_TEST/test_world_copy_paths.py"
  "$GUI_TEST/test_support_placement_controls.py"
  "$GUI_TEST/test_grasp_pose_request.py"
  "$ADP_TEST/test_aerial_swarm_route.py"
  "$BRG_TEST/test_facility_queue_recovery.py"
  "$BRG_TEST/test_marine_replanning.py"
  "$BRG_TEST/test_marine_source_chain.py"
  "$BRG_TEST/test_bluerov_source.py"
  "$BRG_TEST/test_source_ground.py"
  "$BRG_TEST/test_holonomic_watchdog.py"
  "$BRG_TEST/test_fleet_multifloor.py"
  "$BRG_TEST/test_gait_terrain.py"
  "$GUI_TEST/test_experience.py"
  "$GUI_TEST/test_facility_controls.py"
  "$GUI_TEST/test_aerial_route_controls.py"
  "$GUI_TEST/test_architecture_explorer.py"
  "$BRG_TEST/test_fleet_infrastructure.py"
  "$GUI_TEST/test_registry_preview.py"
  "$GUI_TEST/test_workspace_layout.py"
  "$GUI_TEST/test_training_tab.py"
  "$BRG_TEST/test_urdf_springs.py::test_isaac_extracts_passive_physics_before_stripping_import_extensions"
  "$BRG_TEST/test_urdf_springs.py::test_isaac_does_not_discard_malformed_physics_with_plugins"
  "$BRG_TEST/test_wheel_navigation_contract.py::test_selected_urdf_root_reaches_nav2_servers_and_nested_costmaps"
  "$BRG_TEST/test_wheel_navigation_contract.py::test_car_lookahead_follows_turning_radius_arcs"
  "$BRG_TEST/test_wheel_navigation_contract.py::test_robot_limits_reach_dwb"
  "$BRG_TEST/test_gazebo_physics_world.py::test_two_sided_staging_turns_a_wall_face_to_every_free_cell"
  "$BRG_TEST/test_gazebo_physics_world.py::test_vacuum_wall_bases_cover_the_furnished_room_without_editing_the_original"
  "$ADP_TEST/test_r5_2_legged_policy.py::test_mujoco_applies_the_gains_that_come_with_the_targets"
  "scripts/test_arm_pick_place_check.py"
  "scripts/test_screen_urdf_arm.py"
  "scripts/test_sim_nav_mission_fall.py"
  "scripts/test_sim_nav_mission_heading.py"
  "scripts/test_f100_workcell_drive.py"
  "$BRG_TEST/test_mujoco_realtime_factor.py::test_tick_lasts_exactly_the_physics_it_advances"
  "$BRG_TEST/test_mujoco_realtime_factor.py::test_oversleep_is_paid_back_from_the_next_sleep"
  "$BRG_TEST/test_fleet_transport.py::test_infrastructure_merges_the_member_model_transport_goals"
  "$BRG_TEST/test_pointcloud_export.py"
  "$BRG_TEST/test_camera_msgs.py"
  "$BRG_TEST/test_isaac_drive_watchdog.py"
  "$BRG_TEST/test_isaac_odometry.py"
  "$BRG_TEST/test_xacro_expansion.py"
  "$BRG_TEST/test_myagv_pro630.py::test_f100_display_badge_requires_matching_measured_release"
  "$BRG_TEST/test_myagv_pro630.py::test_f100_preset_badge_requires_all_measured_followers"
  "$BRG_TEST/test_myagv_pro630.py::test_f100_nav_badge_requires_both_costmaps_and_the_exact_drive_contract"
  "$BRG_TEST/test_driven_assembly_hold.py::test_the_shipped_mecanum_description_is_covered"
  "$BRG_TEST/test_simulation_clocks.py"
  "$ADP_TEST/test_r3_3_launch_contracts.py"
  "$REG_TEST"/test_go2_qualification.py
  "$BRG_TEST/test_marine_sensors.py"
  "$BRG_TEST/test_marine_controller_validation.py"
  "$REG_TEST"/test_labbot_qualification.py
  "$REG_TEST"/test_bhl_qualification.py
  "$REG_TEST"/test_quadrotor_sitl_qualification.py
  "$ADP_TEST/test_px4_heading_gate.py"
  "$ADP_TEST/test_px4_walkway_scan.py"
  "$ADP_TEST/test_aerial_floor_filter.py"
  "$ADP_TEST/test_aerial_planning_interrupts.py"
  "$GUI_TEST/test_real_world_controls.py"
)

PHYSICS_TESTS=(
  "src/robot_lab_utils/test/test_marine_mujoco_plant.py"
  "$BRG_TEST/test_native_object_catalog.py"
  "src/robot_lab_mujoco/test/test_native_asset_display_grasp_fixture.py"
  "$BRG_TEST/test_native_hand_force.py"
  "$BRG_TEST/test_native_hand.py"
  "$BRG_TEST/test_native_hand_object.py"
  "$BRG_TEST/test_native_hand_lift.py"
  "$GUI_TEST/test_panda_state_diff.py"
  "$BRG_TEST/test_native_control_kinematics.py"
  "$BRG_TEST/test_native_payload_footprint.py"
  "$BRG_TEST/test_simulator_backends.py"
  "$BRG_TEST/test_backend_assets.py::MujocoSmallWheelServoTests"
  "src/robot_lab_mujoco/test/test_native_asset_display.py"
  "src/robot_lab_mujoco/test/test_octopod_control.py"
  "src/robot_lab_mujoco/test/test_booster_policy.py"
  "src/robot_lab_mujoco/test/test_conveyor_belt.py"
  "src/robot_lab_mujoco/test/test_spawner_robot_body.py"
  "src/robot_lab_mujoco/test/test_arm_pick_place.py"
  "src/robot_lab_pybullet/test/test_grip_contacts.py"
  "src/robot_lab_mujoco/test/test_wheel_housing_contacts.py"
  "$BRG_TEST/test_myagv_pro_source.py"
  "$BRG_TEST/test_tiago_source.py"
  "$BRG_TEST/test_articulation_planner.py"
  "$BRG_TEST/test_mujoco_effort.py::test_grip_contact_forces_measure_both_pads_for_the_same_free_object"
  "$BRG_TEST/test_moving_urdf_camera.py"
  "$BRG_TEST/test_molar_backend_contract.py"
  "$BRG_TEST/test_urdf_inertia.py"
  "$BRG_TEST/test_myagv_rollers.py"
  "src/robot_lab_mujoco/test/test_native_gripper_control.py"
  "src/robot_lab_mujoco/test/test_native_arm_bias.py"
  "$BRG_TEST/test_mujoco_world_collision.py"
  "$MAP_TEST/test_r6_1_reset_validation.py"
  "$MAP_TEST/test_r6_2_sensor_disturbance.py"
  "$MAP_TEST/test_r6_3_terrain_aerial.py"
  "$MAP_TEST/test_r6_4_diverse_maps.py"
  "$ADP_TEST/test_px4_mujoco_plant.py"
)

run_tier() {
  local name="$1"; shift
  local files=("$@")
  echo "=== Tier: $name ($((${#files[@]})) test files) ==="
  if [ "$name" = "integration" ] || [ "$name" = "all" ]; then
    if ! command -v ros2 >/dev/null 2>&1; then
      echo "!! ros2 not on PATH — integration tests need a sourced ROS 2 env; skipping."
      return 0
    fi
  fi
  if [ "$name" = "fast" ]; then
    # Mixed files retain their pure helpers here; explicitly marked ROS/xacro
    # cases run in the integration manifest with the installed package index.
    "${PYTEST[@]}" -m 'not integration' "${files[@]}"
  else
    "${PYTEST[@]}" "${files[@]}"
  fi
  echo "=== Tier: $name PASS ==="
}

list_tiers() {
  echo "fast:"
  printf '  %s\n' "${FAST_TESTS[@]}"
  echo "integration:"
  printf '  %s\n' "${INTEGRATION_TESTS[@]}"
  echo "physics:"
  printf '  %s\n' "${PHYSICS_TESTS[@]}"
}

case "${1:-fast}" in
  --list) list_tiers ;;
  fast)        run_tier fast        "${FAST_TESTS[@]}" ;;
  integration) run_tier integration "${INTEGRATION_TESTS[@]}" ;;
  physics)     run_tier physics     "${PHYSICS_TESTS[@]}" ;;
  all)
    run_tier fast        "${FAST_TESTS[@]}"
    run_tier physics     "${PHYSICS_TESTS[@]}"
    run_tier integration "${INTEGRATION_TESTS[@]}"
    ;;
  *) echo "usage: $0 [fast|integration|physics|all|--list]" >&2; exit 2 ;;
esac
