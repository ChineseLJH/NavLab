#!/usr/bin/env bash
set -euo pipefail
echo '66144c707df6a81301d0071213dd1dcfb5191280b25fb0b0940eb990a2299b40  input.pcd' | sha256sum -c -
mkdir "$1"
run() {
    local file="$1/$2"
    shift 2
    ./dfki_map input.pcd "$file.txt" "$@" > "$file.log" 2>&1
    tail -1 "$file.log"
}
run "$1" dfki10 .10 .17 .05 .05 -.67
run "$1" dfki15 .15 .17 .05 .05 -.67
run "$1" dfki20 .20 .17 .05 .05 -.67
run "$1" dfkistep .10 .20 .05 .05 -.67
run "$1" dfki2f .10 .17 36.05 -10.35 .80
run "$1" dfki3f .10 .17 36.05 -10.35 2.22
run "$1" dfki4f .10 .17 36.05 -10.35 3.78
