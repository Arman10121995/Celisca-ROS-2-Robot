#!/usr/bin/env bash
# Install a CUDA torch for JetPack 6 (CUDA 12.6, Python 3.10) beside the user's own
# torch, which stays as it is. The PyPI wheel needs a newer driver than JetPack 6 has.
# torch links against cuDSS, which JetPack does not ship: NVIDIA's wheel provides it.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/ssd_env.sh"
store=$ROBOT_LAB_RUNTIME_ROOT/torch-jp6-cu126
mkdir -p "$store/wheel"

install_wheel() {  # URL SHA256 DIRECTORY
    local wheel=$store/wheel/${1##*/}
    [[ -f $wheel ]] || { curl -fL -o "$wheel.part" "$1" && mv "$wheel.part" "$wheel"; }
    printf '%s  %s\n' "$2" "$wheel" | sha256sum -c -
    rm -rf "${store:?}/$3"
    python3 -m pip install -q --no-deps --no-index --no-compile --target "$store/$3" "$wheel"
}

install_wheel https://pypi.jetson-ai-lab.io/jp6/cu126/+f/46b/b8b13f844b211/torch-2.11.0-cp310-cp310-linux_aarch64.whl \
    46bb8b13f844b2111f6f41abc703d01075a7185e0c587cb002e957ede2b8c8a3 site
install_wheel https://files.pythonhosted.org/packages/4e/7f/0bb96031bdc421c5d2123c0570f7ba391e19c621862ceb20b2361a29ca94/nvidia_cudss_cu12-0.7.1.6-py3-none-manylinux_2_17_aarch64.whl \
    edf9a0d40463841a18e77e34071747ae7ae3145e0af65c976923a9ac125f97ac cudss

source "$(dirname "${BASH_SOURCE[0]}")/gpu_torch_env.sh"
python3 -c "
import torch
assert torch.cuda.is_available(), 'torch does not see the GPU'
print(torch.__version__, torch.cuda.get_device_name(0), torch.ones(4, device='cuda').sum().item())"
