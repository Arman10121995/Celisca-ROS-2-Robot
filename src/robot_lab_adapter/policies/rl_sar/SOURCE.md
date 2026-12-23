# rl_sar locomotion policies

Exported by `scripts/provision_rl_sar_policies.py` from [rl_sar](https://github.com/fan-ziqi/rl_sar) revision `376d42c9b128f963ab08579762d5a216a976ce39` (Apache-2.0, LICENSE copied here). Each directory keeps the upstream `base.yaml`/`config.yaml` contract unchanged; `policy.onnx` is the TorchScript actor exported with opset 17 and checked against it on random inputs (`source.json`).

`go2_moe_cts` is not from rl_sar. `scripts/provision_go2_rl_lab_policy.py` exported it from [go2_rl_lab](https://github.com/wty-yy/go2_rl_lab) revision `6c95d9feef4814c25eb6536e61bb38e1d1d718d4` (MIT, its LICENSE is in the directory) and wrote its contract in rl_sar's format.
