"""Plan on a v7 stage after transforming it into the fixed v3 reference frame."""
import argparse
from pathlib import Path

from height_eval import STAGES, alignment, digest, inputs, read_xyz
from plan import evaluate_grid


def run(folder, experiment, stage, sdf):
    src, stamps, truth, poses, pcd = inputs(folder, experiment, stage)
    trajectory = pcd.parent/STAGES[stage][0]
    info = dict(map=str(pcd), stage=stage, source=str(src), frames=len(stamps),
                sha256={p.name: digest(p) for p in (pcd, trajectory)})
    # Keep terrain and every request in the same 04 coordinate system across heights.
    cloud = alignment(truth, poses)(read_xyz(pcd)) - [-26., 6., .70]
    evaluate_grid(experiment/'plan'/stage, sdf, info, cloud, version=7)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=Path)
    parser.add_argument('experiment', type=Path)
    parser.add_argument('stage', choices=STAGES)
    parser.add_argument('--sdf', type=Path)
    args = parser.parse_args()
    run(args.map, args.experiment, args.stage, args.sdf)
