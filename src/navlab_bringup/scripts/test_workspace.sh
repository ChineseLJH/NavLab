#!/usr/bin/env bash
# Called by ./navlab.sh test with Jazzy and install/setup.bash already sourced.
set -eo pipefail
cd "$(dirname "$0")/../../.."

# Exercise installed modules. Only the standalone experiments need extra imports.
python3 -m navlab_perception.analyze --help >/dev/null
for suite in src/navlab_{bringup,mapping,localization,perception}/test \
             experiments/{navigation,ground_segmentation,stair_detection}; do
    printf '\n%s\n' "$suite"
    # Isolation matters because different experiments have modules named run.py.
    paths=$PYTHONPATH
    if [[ $suite == experiments/stair_detection ]]; then
        paths="$PWD/experiments/ground_segmentation:$paths"
    fi
    PYTHONPATH="$paths" python3 -m unittest discover -s "$suite" -p 'test_*.py'
done
