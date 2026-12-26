#!/usr/bin/env bash
# Source after ssd_env.sh to train legged policies on the Orin's GPU
# (legged_train train --device cuda). Only this shell sees the CUDA torch;
# scripts/provision_jetson_torch.sh installs it.
_robot_lab_gpu_torch_env() {
    local gpu_torch
    gpu_torch=${ROBOT_LAB_RUNTIME_ROOT:-/workspace/molar/robot_lab_runtime}/torch-jp6-cu126
    if [[ ! -f "$gpu_torch/site/torch/__init__.py" || ! -f "$gpu_torch/cudss/nvidia/cu12/lib/libcudss.so.0" ]]; then
        printf '%s\n' 'Robot Lab: no CUDA torch here; run scripts/provision_jetson_torch.sh first.' >&2
        return 1
    fi
    export PYTHONPATH="$gpu_torch/site${PYTHONPATH:+:$PYTHONPATH}"
    # MuJoCo Warp for --physics warp, where scripts/provision_mujoco_warp.sh has installed it.
    if [[ -f "${gpu_torch%/*}/warp-cu12/site/mujoco_warp/__init__.py" ]]; then
        export PYTHONPATH="${gpu_torch%/*}/warp-cu12/site:$PYTHONPATH"
    fi
    export LD_LIBRARY_PATH="$gpu_torch/cudss/nvidia/cu12/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
}
_robot_lab_gpu_torch_env
_lab_gpu_torch_result=$?
unset -f _robot_lab_gpu_torch_env
return "$_lab_gpu_torch_result" 2>/dev/null || exit "$_lab_gpu_torch_result"
