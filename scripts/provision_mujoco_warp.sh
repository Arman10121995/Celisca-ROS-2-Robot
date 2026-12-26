#!/usr/bin/env bash
# Install MuJoCo Warp for GPU physics in legged training (legged_train train --physics warp).
# Warp 1.17.0 is the last PyPI wheel for aarch64 that runs on JetPack 6's CUDA 12 driver.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/ssd_env.sh"
store=$ROBOT_LAB_RUNTIME_ROOT/warp-cu12
mkdir -p "$store/wheel"
rm -rf "$store/site.new"

install_wheel() {  # URL SHA256
    local wheel=$store/wheel/${1##*/}
    [[ -f $wheel ]] || { curl -fL -o "$wheel.part" "$1" && mv "$wheel.part" "$wheel"; }
    printf '%s  %s\n' "$2" "$wheel" | sha256sum -c -
    python3 -m pip install -q --no-deps --no-index --no-compile --target "$store/site.new" "$wheel"
}

install_wheel https://files.pythonhosted.org/packages/6e/4f/a17b1f0ebfeabe37326f01afb6109961f20a0165c1258242f46d10a554f5/warp_lang-1.17.0-py3-none-manylinux_2_34_aarch64.whl \
    5051271048da956a8b94e2db9771ce60ce9591a3ac5bb49037f3d6812d1eea00
install_wheel https://files.pythonhosted.org/packages/df/81/f651b9f3ee97786f375c879c2386734da1d0aba257b654c6c181edb824fd/mujoco_warp-3.17.0-py3-none-any.whl \
    3c7d4a6c27e60c61679d3746c6fa32e55803d22dd2f3faf79bcc3b643d61ae0a
rm -rf "$store/site"
mv "$store/site.new" "$store/site"

PYTHONPATH="$store/site${PYTHONPATH:+:$PYTHONPATH}" python3 -c "
import warp, mujoco_warp
assert warp.is_cuda_available(), 'Warp does not see the GPU'
print('warp', warp.__version__, warp.get_device('cuda').name)"
