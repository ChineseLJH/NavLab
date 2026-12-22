#!/usr/bin/env python3
"""Follow 3D waypoints with velocity-aligned yaw and slope-following pitch."""

import argparse
import math
import signal
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args


def default_config():
    source = Path(__file__).resolve().parent.parent / 'config/waypoints.yaml'
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('navlab_simulation')) / 'config/waypoints.yaml'


DT = 0.05              # 20 Hz
MAX_PITCH = math.radians(20.0)  # 爬坡最大抬头角


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def slew(cur: float, tgt: float, step: float) -> float:
    return cur + max(-step, min(step, tgt - cur))


def quat_to_rpy(q):
    sinr = 2.0 * (q.w * q.x + q.y * q.z)
    cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr, cosr)

    sinp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
    pitch = math.asin(sinp)

    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


def world_to_body(q, vx: float, vy: float, vz: float):
    """Rotate world vector (vx, vy, vz) into body frame using q^-1."""
    qx, qy, qz, qw = -q.x, -q.y, -q.z, q.w
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


class WaypointFollower(Node):
    def __init__(self, cfg_path: Path):
        super().__init__('waypoint_follower')
        cfg = yaml.safe_load(cfg_path.read_text(encoding='utf-8'))
        self.wps = [tuple(float(v) for v in wp[:3]) for wp in cfg['waypoints']]
        self.loop = cfg.get('loop', False)
        self.v_max = cfg.get('max_vel', 1.2)
        self.w_max = cfg.get('max_yaw_rate', 1.0)
        self.a_max = cfg.get('max_acc', 0.6)
        self.tol = cfg.get('pos_tol', 0.20)

        self.pose = None  # (x, y, z, q)
        self.idx = 0
        self.cmd = [0.0] * 6  # vx, vy, vz, wx, wy, wz

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self._odom_cb, 10)
        self.create_timer(DT, self._step)
        self.get_logger().info(f'已加载 {len(self.wps)} 个航点（速度朝向模式）: {cfg_path}')

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, p.z, msg.pose.pose.orientation)

    def _pub(self, vals=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)):
        t = Twist()
        t.linear.x, t.linear.y, t.linear.z = map(float, vals[:3])
        t.angular.x, t.angular.y, t.angular.z = map(float, vals[3:])
        self.pub.publish(t)

    def _step(self):
        if self.pose is None or self.idx >= len(self.wps):
            return self._pub()

        x, y, z, q = self.pose
        roll, pitch, yaw = quat_to_rpy(q)
        tx, ty, tz = self.wps[self.idx]
        dx, dy, dz = tx - x, ty - y, tz - z
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)

        if dist < self.tol:
            self.get_logger().info(f'到达航点 {self.idx + 1}/{len(self.wps)}: ({tx}, {ty}, {tz})')
            self.idx = (self.idx + 1) % len(self.wps) if self.loop else self.idx + 1
            if self.idx >= len(self.wps):
                self.get_logger().info('全部航点完成，停车。')
                return self._pub()
            return

        # 朝向自动对准前进方向；爬坡/下坡时自动抬头/低头（FLU 右手系抬头为负 pitch）
        horiz = math.hypot(dx, dy)
        tgt_yaw = math.atan2(dy, dx) if horiz > 0.15 else yaw
        tgt_pitch = max(-MAX_PITCH, min(MAX_PITCH, -math.atan2(dz, horiz))) if horiz > 0.15 else 0.0

        dyaw = wrap(tgt_yaw - yaw)
        dpitch = wrap(tgt_pitch - pitch)
        droll = wrap(-roll)

        # 转弯角度大时先放慢线速度，模拟真实车辆/机器人先转正再走
        turn_scale = max(0.15, math.cos(dyaw)) if abs(dyaw) < math.pi / 2 else 0.0
        spd = min(self.v_max, 0.9 * dist) * turn_scale
        wvx, wvy, wvz = (dx / dist * spd, dy / dist * spd, dz / dist * spd) if dist > 1e-6 else (0.0, 0.0, 0.0)
        bvx, bvy, bvz = world_to_body(q, wvx, wvy, wvz)

        wx = max(-self.w_max, min(self.w_max, 2.0 * droll))
        wy = max(-self.w_max, min(self.w_max, 1.8 * dpitch))
        wz = max(-self.w_max, min(self.w_max, 1.5 * dyaw))

        dv, dw = self.a_max * DT, 1.5 * DT
        tgts = (bvx, bvy, bvz, wx, wy, wz)
        steps = (dv, dv, dv, dw, dw, dw)
        self.cmd = [slew(c, t, s) for c, t, s in zip(self.cmd, tgts, steps)]
        self._pub(self.cmd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path, nargs='?')
    args = parser.parse_args(remove_ros_args()[1:])
    # A paused simulation clock must not block the final stop command.
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = WaypointFollower(args.config or default_config())
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if rclpy.ok():
            node._pub()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
