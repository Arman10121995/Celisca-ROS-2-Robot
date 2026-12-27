# Fetch and Ginger fixed-base trials, December 27

**No backend qualified.** Six isolated Display runs on `nav_empty` at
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
