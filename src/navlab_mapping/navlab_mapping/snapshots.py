"""Strict ROS 2 MCAP reader for the simulated collocated IMU and LiDAR."""
import rosbag2_py as rb
from rclpy.serialization import deserialize_message


def messages(bag, topic, cls):
    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(bag), storage_id='mcap'), rb.ConverterOptions('', ''))
    reader.set_filter(rb.StorageFilter(topics=[topic]))
    last = -1
    while reader.has_next():
        msg = deserialize_message(reader.read_next()[1], cls)
        t = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if t <= last or msg.header.frame_id != 'lidar_link':
            raise ValueError(f'Expected ordered {topic} in lidar_link')
        last = t
        yield t, msg
