"""Build world-frame sensor waypoints for each BuildingFull route."""
from pathlib import Path

import yaml


DEFAULT_HEIGHT = .50


def add_height(parser):
    parser.add_argument('--height-m', type=float, choices=(.50, .70), default=DEFAULT_HEIGHT,
                        help='Nominal sensor height on level ground in metres (default 0.50)')


def north_route(direction, height_m=DEFAULT_HEIGHT):
    return flight_route('north', direction, height_m)


def flight_route(route_name, direction, height_m):
    here = Path(__file__).resolve()
    paths = {'north': here.with_name('north.yaml'),
             'north_survey': here.with_name('north_survey.yaml'),
             'north_loops': here.with_name('north_loops.yaml'),
             'south': here.parents[2]/'src/navlab_simulation/config/waypoints.yaml'}
    route = yaml.safe_load(paths[route_name].read_text())
    points = [p[:3] for p in route['waypoints']]  # ignore optional yaw notes
    route['waypoints'] = points[:7] if direction == 'short' else points
    offset = height_m - points[0][2]
    for point in points:
        point[2] = round(point[2] + offset, 6)
    if direction == 'descent':
        points.reverse()
    return route
