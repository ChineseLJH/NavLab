"""Use the simulation package's mounting convention even in non-ROS planning tools."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src/navlab_simulation/scripts'))
from lidar_mount import DEFAULT_PITCH, add_mount, coefficients, main, to_body
