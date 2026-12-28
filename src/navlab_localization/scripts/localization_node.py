#!/usr/bin/env python3
"""Pair standard frontend outputs and publish the global correction on sensor time."""
import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, TransformStamped
from message_filters import Subscriber, TimeSynchronizer
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage

from navlab_evaluation.performance import ns
from navlab_localization.bbs import localizer_from_map
from navlab_mapping.recorder import xyz


def fill(position, orientation, pose):
    position.x, position.y, position.z, orientation.x, orientation.y, orientation.z, orientation.w = pose.tolist()


def run(node):
    ref = node.declare_parameter('map_id', '').value
    method = node.declare_parameter('method', 'gicp').value
    config = node.declare_parameter('config', '').value
    bbs_config = node.declare_parameter('bbs_config', '').value
    node.declare_parameter('initial_map_odom', Parameter.Type.DOUBLE_ARRAY)
    initial = node.get_parameter_or('initial_map_odom').value
    hz = node.declare_parameter('update_hz', 1.0).value
    if not ref or not math.isfinite(hz) or hz <= 0:
        raise ValueError('Set map_id and a positive update_hz')
    interval = round(1e9 / hz)
    publish_tf = node.declare_parameter('publish_tf', True).value
    tf = node.create_publisher(TFMessage, '/tf', 16) if publish_tf else None
    poses = node.create_publisher(PoseStamped, '/localization/pose', 16)
    status = node.create_publisher(DiagnosticArray, '/localization/status', 16)

    def report(stamp, level, message, **values):
        fields = [KeyValue(key=k, value=str(v)) for k, v in dict(method=method, **values).items()
                  if v is not None]
        diag = DiagnosticStatus(level=level, name='navlab/localization', hardware_id=adapter.map_id,
                                message=message, values=fields)
        msg = DiagnosticArray(status=[diag])
        msg.header.stamp = stamp
        status.publish(msg)

    with localizer_from_map(method, ref, config, initial, bbs_config) as tracker:
        adapter = tracker.registration
        last_pair = None
        tracking = False

        def receive(odom, cloud):
            nonlocal last_pair, tracking
            stamp = cloud.header.stamp
            t = ns(stamp)
            try:
                if (odom.header.frame_id, odom.child_frame_id, cloud.header.frame_id) != (
                        'odom', 'base_link', 'base_link'):
                    raise ValueError('Expected odom -> base_link and cloud in base_link')
                if t < 0 or (last_pair is not None and t <= last_pair):
                    raise ValueError('Non-increasing synchronized timestamp')
                last_pair = t
                p, q = odom.pose.pose.position, odom.pose.pose.orientation
                odom_body = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
                if tracker.last_stamp is None or t - tracker.last_stamp >= interval:
                    match = tracker.update(t, odom_body, xyz(cloud))
                    tracking = match.accepted
                    report(stamp, DiagnosticStatus.OK if tracking else DiagnosticStatus.WARN,
                           match.status, iterations=match.iterations, inliers=match.inliers,
                           score=match.score, elapsed_ms=match.elapsed_ms,
                           bbs_ms=match.bbs_ms, bbs_score=match.bbs_score,
                           last_accepted_ns=tracker.last_accepted)
                if not tracking:
                    return
                pose = PoseStamped()
                pose.header.stamp = stamp
                pose.header.frame_id = 'map'
                fill(pose.pose.position, pose.pose.orientation, tracker.predict(odom_body))
                poses.publish(pose)
                if tf is not None:
                    transform = TransformStamped(header=pose.header, child_frame_id='odom')
                    fill(transform.transform.translation, transform.transform.rotation, tracker.map_odom)
                    tf.publish(TFMessage(transforms=[transform]))
            except (ValueError, RuntimeError) as exc:
                tracking = False
                report(stamp, DiagnosticStatus.ERROR, str(exc))

        sync = TimeSynchronizer([Subscriber(node, Odometry, '/lio/odom', qos_profile=16),
                                 Subscriber(node, PointCloud2, '/lio/cloud_body', qos_profile=16)], 16)
        sync.registerCallback(receive)
        node.get_logger().info(f'{method} ready on {adapter.map_id}')
        rclpy.spin(node)


def main():
    rclpy.init()
    node = rclpy.create_node('localization')
    try:
        run(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
