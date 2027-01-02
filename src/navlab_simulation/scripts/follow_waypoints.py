#!/usr/bin/env python3
"""Follow 3D waypoints with velocity-aligned yaw and slope-following pitch."""

import argparse
import math
import os
import signal
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args


def package_share():
    source = Path(__file__).resolve().parent.parent
    if (source / 'config/waypoints.yaml').is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('navlab_simulation'))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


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
        model = ET.parse(package_share() / 'models/lidar_platform/model.sdf')
        motion = model.find("./model/plugin[@name='navlab::MotionSystem']")
        self.period = float(motion.findtext('command_period'))
        speed = float(motion.findtext('max_linear_speed'))
        rate = float(motion.findtext('max_angular_speed'))
        self.brake = float(motion.findtext('max_linear_deceleration'))
        self.max_pitch = math.radians(float(motion.findtext('max_pitch_deg')))
        # Legacy routes may request a lower cruise speed or earlier braking.
        self.v_max = min(speed, float(cfg.get('max_vel', speed)))
        self.w_max = min(rate, float(cfg.get('max_yaw_rate', rate)))
        self.brake = min(self.brake, float(cfg.get('max_acc', self.brake)))
        self.tol = cfg.get('pos_tol', 0.20)

        self.pose = None  # (x, y, z, q)
        self.idx = 0
        self.stopping = False
        self.still_frames = 0
        self.last_stamp = None

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self._odom_cb, 10)
        self.create_timer(self.period, self._step)
        self.chinese = os.environ.get('NAVLAB_LANG') == 'zh'
        self.get_logger().info(
            f'已加载 {len(self.wps)} 个航点（速度朝向模式）: {cfg_path}' if self.chinese else
            f'Loaded {len(self.wps)} waypoints (velocity-aligned heading): {cfg_path}')

    def _odom_cb(self, msg: Odometry):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.idx = 0
            self.stopping = False
            self.still_frames = 0
        if stamp == self.last_stamp:
            return
        self.last_stamp = stamp
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, p.z, msg.pose.pose.orientation)
        if self.stopping:
            v, w = msg.twist.twist.linear, msg.twist.twist.angular
            still = max(math.hypot(v.x, v.y, v.z), math.hypot(w.x, w.y, w.z)) < 1e-3
            self.still_frames = self.still_frames + 1 if still else 0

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

        final = not self.loop and self.idx == len(self.wps) - 1
        if final and (self.stopping or dist < min(self.tol, 0.03)):
            self.stopping = True
            if self.still_frames >= 5:
                self.stopping = False
                self.still_frames = 0
                if dist < self.tol:
                    self.idx += 1
                    message = (f'全部航点完成，停车。终点误差 {dist:.3f} m' if self.chinese else
                               f'All waypoints reached. Stopped with a final error of {dist:.3f} m')
                    self.get_logger().info('[navlab:route_complete] ' + message)
            return self._pub()
        if not final and dist < self.tol:
            label = '到达航点' if self.chinese else 'Reached waypoint'
            self.get_logger().info(f'{label} {self.idx + 1}/{len(self.wps)}: ({tx}, {ty}, {tz})')
            self.idx = (self.idx + 1) % len(self.wps)
            return

        # 朝向自动对准前进方向；爬坡/下坡时自动抬头/低头（FLU 右手系抬头为负 pitch）
        horiz = math.hypot(dx, dy)
        tgt_yaw = math.atan2(dy, dx) if horiz > 0.15 else yaw
        tgt_pitch = max(-self.max_pitch, min(self.max_pitch, -math.atan2(dz, horiz))) if horiz > 0.15 else 0.0

        dyaw = wrap(tgt_yaw - yaw)
        dpitch = wrap(tgt_pitch - pitch)
        droll = wrap(-roll)

        # 转弯角度大时先放慢线速度，模拟真实车辆/机器人先转正再走
        turn_scale = max(0.15, math.cos(dyaw)) if abs(dyaw) < math.pi / 2 else 0.0
        # Reserve one command period for feedback before braking: v*period + v²/(2a) <= d.
        margin = self.brake * self.period
        approach = math.sqrt(margin * margin + 2 * self.brake * dist) - margin
        spd = min(self.v_max, approach, 0.9 * dist) * turn_scale
        wvx, wvy, wvz = (dx / dist * spd, dy / dist * spd, dz / dist * spd) if dist > 1e-6 else (0.0, 0.0, 0.0)
        bvx, bvy, bvz = world_to_body(q, wvx, wvy, wvz)

        # Convert Euler rates to body angular velocity, including yaw on slopes.
        yaw_rate = max(-self.w_max, min(self.w_max, 1.5 * dyaw))
        pitch_rate = 1.8 * dpitch
        wx = 2.0 * droll - yaw_rate * math.sin(pitch)
        wy = pitch_rate * math.cos(roll) + yaw_rate * math.sin(roll) * math.cos(pitch)
        wz = -pitch_rate * math.sin(roll) + yaw_rate * math.cos(roll) * math.cos(pitch)
        self._pub((bvx, bvy, bvz, wx, wy, wz))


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
    node = WaypointFollower(args.config or package_share() / 'config/waypoints.yaml')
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
