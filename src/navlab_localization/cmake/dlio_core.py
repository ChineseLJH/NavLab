"""Extract synchronous DLIO operations from the pinned ROS 2 source."""
from pathlib import Path
import sys

root, output = map(Path, sys.argv[1:])
header = (root / 'include/dlio/odom.h').read_text()
source = (root / 'src/dlio/odom.cc').read_text()


def section(text, start, end):
    first = text.index(start)
    return text[first:text.index(end, first)]


def replace(text, before, after):
    if text.count(before) != 1:
        raise ValueError(f'Unexpected DLIO revision near {before}')
    return text.replace(before, after)


# Keep upstream state types and estimator methods, omit ROS I/O and timers.
core = (section(header, '/***', '// ROS') + section(header, '// BOOST', '#include <pcl_conversions') +
        'class dlio::OdomNode {\npublic:\n  explicit OdomNode(double); void initializeFilters();\n' +
        section(header, '  struct State;', '  void getParams') +
        section(header, '  void initializeInputTarget', '  void initializeDLIO') +
        section(header, '  void getNextPose', '  sensor_msgs::msg::Imu') +
        section(header, '  void updateKeyframes', '  void pauseSubmap') +
        header[header.index('  // Flags'):].replace('rclcpp::Time', 'int64_t'))
core += section(source, 'void dlio::OdomNode::initializeInputTarget', 'void dlio::OdomNode::initializeDLIO')
core += section(source, 'void dlio::OdomNode::getNextPose', 'sensor_msgs::msg::Imu::SharedPtr dlio::OdomNode::transformImu')
core += section(source, 'void dlio::OdomNode::computeMetrics', 'void dlio::OdomNode::pauseSubmapBuildIfNeeded')
# All IMU samples through the scan and the previous submap are ready at entry.
core = replace(core, section(core, '  this->new_submap_is_ready =', '  if (this->new_submap'), '')
core = replace(core, 'this->new_submap_is_ready && ', '')
core = replace(core, section(core, '    // Wait for the latest IMU', '  }\n\n  auto imu_it'), '    return false;\n')
core = replace(core, section(core, '    this->publish_keyframe_thread =', '  }\n\n  lock.unlock();'), '')
core = core.replace('this->pauseSubmapBuildIfNeeded();', '')
# The upstream median loop reads one point past the end.
core = replace(core, 'i <= this->original_scan->points.size()', 'i < this->original_scan->points.size()')
output.write_text(core)

# Reuse upstream initialization with the simulation parameters supplied by the adapter.
with output.open('a') as file:
    file.write('void dlio::OdomNode::initializeFilters() {\n')
    file.write(section(source, '  this->T = Eigen::Matrix4f::Identity();', '  // CPU Specs'))
    file.write('}\n')
