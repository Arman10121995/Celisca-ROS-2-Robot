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
