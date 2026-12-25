#!/usr/bin/env bash
# Keep the pinned GLIM binaries private to the odometry adapter.
set -euo pipefail

source /etc/os-release
if [[ "$VERSION_ID" != 24.04 || $(dpkg --print-architecture) != amd64 ]]; then
    echo "GLIM binaries require Ubuntu 24.04 amd64" >&2
    exit 1
fi

root=${NAVLAB_GLIM_ROOT:-/opt/navlab/glim}
mkdir -p "$root"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

koide=https://koide3.github.io/ppa/ubuntu2404
cuda=https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64
ubuntu=https://archive.ubuntu.com/ubuntu/pool/universe/m/metis

fetch() {
    local file="$tmp/${2##*/}"
    curl -fsSL --retry 3 "$2" -o "$file"
    echo "$1  $file" | sha256sum --check
    dpkg-deb -x "$file" "$root"
}

fetch ab24cdd5afad4cd794a5b273032730b80685cac08dbcbc8cf07e46cac814ea49 "$ubuntu/libmetis5_5.1.0.dfsg-7build3_amd64.deb"
fetch 31b32f49b31e3f661435155a625c24ed3db4c548a5a523cd64cf64c2482d692f "$cuda/cuda-cudart-13-1_13.1.80-1_amd64.deb"
fetch 257cbe2edf232cbce64f3bac45060c6e56f1b17ead939b415ae7247557cb4e66 "$koide/libgtsam-notbb-dev_4.3.0_amd64.deb"
fetch 320d224d18b9470cae2945b227425a8a74de620d9b3064da340261b8a85db848 "$koide/libgtsam-points-cuda13.1-dev_1.2.2_amd64.deb"
fetch 07a56df1ce2c32f33ec7a5d133217702364ebf0f1f544e6b0fb812d6b3206500 "$koide/ros-jazzy-glim-cuda13.1_1.2.2-0noble_amd64.deb"

test -f "$root/opt/ros/jazzy/lib/libodometry_estimation_gpu.so"
