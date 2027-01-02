"""Shared controller selection for the two closed-loop Gazebo trials."""
import argparse
from pathlib import Path


def parse_options(*, tower, argv=None):
    parser = argparse.ArgumentParser(
        description='Follow the fixed tower route' if tower else 'Outdoor BuildingFull navigation',
        allow_abbrev=False)
    parser.add_argument('out', type=Path, help='New trial directory')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--controller', choices=('mppi', 'lookahead'), default='mppi',
                      help='Planar controller (default: mppi). Lookahead is a comparison baseline.')
    smooth = parser.add_mutually_exclusive_group()
    smooth.add_argument('--smooth', action='store_true', default=None,
                        help='Constrained Smoother (default except for replay)')
    smooth.add_argument('--no-smooth', dest='smooth', action='store_false',
                        help='Raw reference (tower: legacy lookahead only)')
    if tower:
        parser.add_argument('--legacy-costs', action='store_true',
                            help='Reproduce the original tower MPPI cost grid without a boundary gradient')
        mode.add_argument('--nav2', dest='controller', action='store_const', const='mppi',
                          help='Legacy alias for the default MPPI trial')
        mode.add_argument('--smooth-lookahead', action='store_true',
                          help='Legacy alias for smoothed lookahead')
    else:
        parser.add_argument('--planner', choices=('astar', 'dijkstra', 'scipy'), default='astar',
                            help='A* (default), zero heuristic, or historical SciPy Dijkstra')
        parser.add_argument('--baseline', action='store_true', help='Do not add the crate')
        parser.add_argument('--replay-plans', type=Path,
                            help='Use archived plans.json on live start and blockage, skipping search and smoothing')
        parser.add_argument('--nav2-params', type=Path, help='Override the trial plugin YAML')
        mode.add_argument('--mppi', dest='legacy_mppi', action='store_true',
                          help='Legacy MPPI trial on raw paths unless --smooth is also given')
    args = parser.parse_args(argv)
    if tower:
        if args.smooth_lookahead:
            if args.smooth is False:
                parser.error('--smooth-lookahead conflicts with --no-smooth')
            args.controller = 'lookahead'
        if args.smooth is False and args.controller == 'mppi':
            parser.error('Tower MPPI requires a checked, smoothed reference')
        if args.legacy_costs and args.controller != 'mppi':
            parser.error('--legacy-costs applies only to tower MPPI')
        args.smooth = args.smooth is not False
    else:
        if args.replay_plans is not None:
            if args.smooth or args.baseline or args.planner != 'astar':
                parser.error('Replay replaces search and smoothing in the crate trial')
            args.smooth = False
        elif args.smooth is None:
            args.smooth = not args.legacy_mppi
        if args.nav2_params and args.controller == 'lookahead' and not args.smooth:
            parser.error('--nav2-params requires a Nav2 plugin')
    return args
