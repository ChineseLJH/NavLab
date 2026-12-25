#!/usr/bin/env bash
# Build only the pinned sources, and keep all generated files inside build/.
set -eo pipefail
cd "$(dirname "$0")/../../.."
root="$PWD/build/navlab_kiss"
mkdir -p "$root"
for name in kiss-icp kiss-slam; do
    repo="$PWD/src/third_party/$name"
    git_local=(git -c "safe.directory=$repo" -C "$repo")
    revision=$("${git_local[@]}" rev-parse HEAD)
    expected=$(python3 -c 'import sys,yaml; print(yaml.safe_load(open("src/third_party/third_party.repos"))["repositories"][sys.argv[1]]["version"])' "$name")
    if [[ $revision != "$expected" || -n $("${git_local[@]}" status --porcelain) ]]; then
        echo "Expected clean $name at $expected" >&2
        exit 1
    fi
    mkdir -p "$root/$name-$revision"
    "${git_local[@]}" archive HEAD | tar -x -C "$root/$name-$revision"
    if [[ $name == kiss-icp ]]; then icp=$revision; else slam=$revision; fi
done
python3 -m venv --system-site-packages "$root/venv"
python="$root/venv/bin/python"
export PIP_DISABLE_PIP_VERSION_CHECK=1
"$python" -m pip install scikit-build-core==0.11.6 pybind11==2.13.6 pathspec==1.1.1
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-3}
wheels=$(mktemp -d "$root/wheels.XXXXXX")
test -d "$root/kiss-icp-$icp/cpp/kiss_icp"
"$python" -m pip wheel -v --no-build-isolation --no-deps -w "$wheels" \
    "$root/kiss-icp-$icp/python" "$root/kiss-slam-$slam"
"$python" -m pip install --no-deps --force-reinstall "$wheels"/*.whl
"$python" -m pip install -r src/navlab_mapping/config/kiss_runtime.txt
"$python" -m pip freeze --local > "$root/packages.txt"
"$python" -I - "$icp" "$slam" "$wheels" <<'PY'
import hashlib, json, sys
from pathlib import Path
import kiss_icp, kiss_slam
from kiss_slam.slam import KissSLAM
root = Path(sys.prefix).parent
modules = {m.__name__: m.__file__ for m in (kiss_icp,kiss_slam)}
if not all(Path(p).is_relative_to(sys.prefix) for p in modules.values()):
    raise RuntimeError('Expected local KISS wheels')
meta = dict(icp=sys.argv[1], slam=sys.argv[2], modules=modules, python=sys.version,
            wheels={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in Path(sys.argv[3]).glob('*.whl')})
(root/'sources.json').write_text(json.dumps(meta,indent=2)+'\n')
PY
