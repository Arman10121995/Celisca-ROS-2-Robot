# Fetch and Ginger fixed-base trials, December 27

**First round only.** Six isolated Display runs on `nav_empty` at
`d0f1c8f4` ended with exit code 1. No variant was registered. The
[partial records](partial.json) list position phases that met the original
settling checks before the interruption. These counts do not verify
minimum travel, continuous rolls, Stop or the watchdog.

| Robot | MuJoCo | PyBullet | Isaac |
|---|---|---|---|
| Fetch | 8/9, torso failed | 9/9 | 9/9 |
| Ginger | 48/49, knee failed | 48/49, Right_3_3 failed | 11 of 17 recorded, 32 unrecorded |

Five screens rejected the change of command ID after requesting Stop.
The simulator revokes the old ID when stopping. The checker now requires
a successful service response and a fresh ID with the expected holding
status at Stop, then another fresh ID at heartbeat loss. The model
fingerprint must remain unchanged. Ginger on Isaac changed ID during a
joint move. That remains an error.

The next trials use the [updated bench models](../../../ASSET_EXTENSION_GUIDE.md#local-fetch-and-ginger-arm-controls).
The original files stay on the SSD under
`$ROBOT_LAB_RUNTIME_ROOT/local-arm-bench/<robot>/<backend>/<run>/`.
Use the recorded hashes to check `progress.json`, `screen.err` and
`receipt.json`. A successful registration requires a complete report.

## December 28 fixed-base screens

[Round 2](round2-2026-12-28.json) used revision `b6d5c871` and the same
source import. All six sessions used Display on `nav_empty`. The three
complete passes are now registered locally. Each pass includes Stop
and heartbeat loss with separate new command IDs.

| Variant | PyBullet | MuJoCo | Isaac |
|---|---|---|---|
| Fetch | 9 position and 3 roll checks passed | 9 position checks passed, all 3 rolls failed | 9 position checks passed, all 3 rolls failed |
| Ginger | 49 position checks passed | 49 position checks passed | 18 of 24 recorded checks passed, 25 unrecorded |

Fetch's MuJoCo wrist roll barely moved, and the forearm continued forward
on a reverse command. Isaac recorded excessive speed or residual motion
on all three. Ginger's Isaac screen ended during a feedback interruption
with an unexpected change of command ID. Six finger checks had already
failed. Retain the failure even if subsequent attempts succeed.

The next Fetch trial adds reflected inertia on the rolls and changes
speed feedback independently on MuJoCo and Isaac. Ginger gets reflected
inertia and higher position gains on light Isaac fingers. Only a new
complete screen can register a backend. The mobile bases remain fixed.

## December 29 controls and GUI

[Bench screens](screens-2026-12-29.json) and [GUI runs](gui-2026-12-29.json)
cover fixed-base Display on `nav_empty` only. The GUI launches the selected
robot, jogs the elbow, returns Home and checks Stop. Fetch also runs the
three continuous rolls in both directions with zero-speed intervals.

| Local model | MuJoCo | PyBullet | Isaac |
|---|---|---|---|
| Ginger | Bench and GUI passed | Bench and GUI passed | All 49 joint checks, Stop, watchdog and GUI passed |
| Fetch | All 9 position and 3 roll checks, Stop and watchdog passed. A GUI repeat measured 0.0103 rad/s after zero speed. Revised inertia and damping then passed the full bench and GUI. | Bench and GUI passed | Position checks passed after a startup fix. A zero-speed brake reduced measured creep to at most 0.0002 rad/s. Forearm reverse reached 0.3336 rad/s for a 0.3 request. Registration stayed disabled and the GUI refused the unavailable backend. |

The screen waits for acknowledgement of its heartbeat before sending
targets. Registration preserves evidence files on the SSD and replaces
a backend's active measurements only after a complete screen of the
changed drive. Other qualified backend drives must still match.
Neither bench exercises a mobile base.

## December 30 Fetch

[Isaac fixed-base screen](isaac-fixed-2026-12-30.json) passed on
`nav_empty` in Display. The previous wrist reverse reached 0.3318 rad/s.
Doubling the correction gain for excess travel during commanded motion
kept the same correction cap and zero-speed brake. All nine positions,
three bidirectional rolls, Stop and heartbeat loss passed. The largest
residual roll speed at rest was 0.0002 rad/s.

[First mobile MuJoCo attempt](mobile-mujoco-first.json) used a free
chassis with two sliding supports. Straight travel reached 0.158 m/s
but arcs slowed to 0.025 and 0.028 m/s. The separate loss trial began
at just 0.052 m/s and the arm session changed command IDs mid-screen.
No registration was made. The follow-up opts into DriveHold, which
holds settled position joints through bounded chassis reactions.
Velocity channels still block driving when moving.

The [Isaac GUI exercise](isaac-gui-2026-12-30.json) then passed for the
registered fixed-base profile. Elbow Stop drift was 0.00113 rad.

[MuJoCo with DriveHold](mobile-mujoco-hold.json) measured 0.182 m/s
straight, 0.171 and 0.170 m/s in the two arcs, −0.120 m/s reversing,
0.342 rad/s spinning and zero at Stop. In the separate command-loss
trial it coasted 0.088 m and settled. The arm passed six position
checks before the controller revoked the session. The last completed
check was shoulder lift. The whole mobile screen remains failed.

[PyBullet before inertia correction](mobile-pybullet-first.json) stayed
stationary throughout the driving sequence. The importer reported zeroing
the base and both finger inertias. The wrist roll also failed with residual
speeds of 0.0127 and 0.0129 rad/s. These are separate failures. Repeat
both checks with the repaired model. The first loss run measured only
2.396 simulated seconds in three wall seconds, so the repeat measures
the full interval by odometry stamps.

## Mobile registration on December 30

The corrected local Fetch model passed three independent Display checks
on `nav_empty` in [Isaac](mobile-isaac-r2.json) and [MuJoCo](mobile-mujoco-r3.json).
The checks cover the commanded driving sequence, loss of command while
moving and the full arm screen with Stop and heartbeat loss. Both are now
in the local registry under **Fetch → Mobile base**. These receipts
cover direct ROS commands. GUI driving and higher modes remain separate.

[PyBullet](mobile-pybullet-r3.json) still failed to drive. In a separate
diagnostic the wheels turned over 15 radians while the body displaced
less than a millimetre. The wrist still moved at 0.0127 rad/s after the
second stop. The next trial adds compliance at the passive supports and
0.01 kg m² of simulation inertia at the wrist on this backend only.

## PyBullet mobile Fetch follow-up

[Round four](mobile-pybullet-r4.json) passed the drive, command-loss and arm checks
together after the support and wrist changes. Local registration for
`asset_fetch_drive` now covers PyBullet, MuJoCo and Isaac in Display on
`nav_empty`. The original imported model is unchanged.
