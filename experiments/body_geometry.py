"""Simulation geometry for the baseline cylinder and rigid front-mounted torso. All dimensions are in metres."""
from dataclasses import dataclass
from math import isfinite


PROFILE = 'support_cylinder_v1'


@dataclass(frozen=True)
class Body:
    """Gravity aligned, centred above the support point. Margin is radial only."""

    radius: float = .30
    margin: float = .20
    bottom: float = .17
    top: float = .70

    def __post_init__(self):
        if not (all(isfinite(v) for v in (self.radius, self.margin, self.bottom, self.top))
                and self.radius > 0 and self.margin >= 0 and 0 <= self.bottom < self.top):
            raise ValueError('Invalid body dimensions in metres')

    @property
    def reach(self):
        return self.radius + self.margin


@dataclass(frozen=True)
class FrontBody:
    """Front-edge optical origin, axes aligned with the carrier after mount rotation."""
    length: float = .60
    width: float = .30
    bottom: float = .17
    top: float = .70
    lidar_height: float = .50
    housing_radius: float = .045
    housing_bottom: float = .02  # Relative to optical origin, from housing visual.
    housing_top: float = .10

    @property
    def center(self):
        return (-self.length/2, 0., (self.bottom+self.top)/2 - self.lidar_height)

    @property
    def half(self):
        return (self.length/2, self.width/2, (self.top-self.bottom)/2)
