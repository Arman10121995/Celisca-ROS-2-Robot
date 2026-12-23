# Berkeley Humanoid Lite leg policy f3_v1

- **Source:** [promaaa/firefighter-robot](https://github.com/promaaa/firefighter-robot), `policies/f3_v1/policy.onnx` at
  `f6cc0de756dae0f1ea16f8ebd32e181d1e45244d`. MIT, Copyright (c) 2026 Team SOBANG ([LICENSE](LICENSE)).
- **What it is:** the upstream Berkeley biped policy, fine-tuned with a command mix that holds turns on the spot.
  45 inputs, 12 leg actions, 25 Hz. The arms hold their default pose.
- **Configuration:** the upstream `policy_humanoid_legs.yaml` with this checkpoint, written by
  `scripts/provision_bhl_fork_policy.py`. The network is unchanged; its SHA-256 is in `source.json`.
- **Known behaviour:** it holds ±0.5 rad/s turns, but does not turn at ±0.3 rad/s without the lab's yaw servo
  (`bhl_enable_yaw_servo`), and walks at about 70 % of a 0.25–0.35 m/s command. It does not walk backwards.
- **Lab settings:** `lab_adapter.yaml` (ours, not part of the source) turns that servo on and scales forward commands
  by 1.4. The controller reads it when launch leaves the servo at `auto`; the scale always applies. Measurements:
  `docs/status/evidence/r53-bhl-fork-policy-2026-12-23/README.md`.
