"""The merged scan does not depend on the LiDAR cloud layout.

The merger reads x, y, z by name, so the same points must give the same merged LaserScan
whether a cloud comes from the real MID-70 driver as it runs today, in the simulator's layout
(the driver's point plus a per-point `time`), or as a plain aligned x, y, z, intensity cloud.

The test starts the merger and the cloud-to-scan node with the package's own config
(launch/mara_lidar_merge.launch.py), puts the three LiDAR frames on the target frame with
static transforms, publishes the same walls on the three LiDAR topics in each layout in turn,
and compares the merged scans. The walls are sized so that no horizontal slice reaches the
merger's ground filter minimum, so the result does not depend on its random sampling.
Each cloud also carries a few no-return points at 0, 0, 0, as the real driver and the simulator
send them; the merger's footprint crop box must remove them, so no beam may be closer than the
walls.

Run: colcon test --packages-select ros2_laser_scan_merger
"""

import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_ros.actions
import launch_testing.actions
import numpy as np
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField

TARGET_FRAME = 'mara_top_deck'       # the merger's target_frame (prefix + top_deck)
SCAN_TOPIC = '/mid70/merged_scan'
# topic, frame, mount on the target frame: x, y, z (m), yaw (rad)
LIDARS = [
    ('/mid70/front_scan/points', 'test_front_lidar', (0.87, 0.0, 0.0, 0.0)),
    ('/mid70/right_scan/points', 'test_right_lidar', (0.0, -0.5, 0.0, -math.pi / 2)),
    ('/mid70/left_scan/points', 'test_left_lidar', (0.0, 0.5, 0.0, math.pi / 2)),
]

# The real driver and the simulator send a point with no return as 0, 0, 0. After the move to
# the target frame it sits on the LiDAR itself, inside the robot's footprint crop box.
NO_RETURNS = np.zeros((5, 3))

# name -> (fields as (name, offset, PointField type, numpy type), point_step in bytes)
F32, U8 = (PointField.FLOAT32, '<f4'), (PointField.UINT8, 'u1')
LAYOUTS = {
    # the real driver today (livox_ros2_driver, xfer_format 0): packed, no time
    'driver_xfer0': ([('x', 0, *F32), ('y', 4, *F32), ('z', 8, *F32), ('intensity', 12, *F32),
                      ('tag', 16, *U8), ('line', 17, *U8)], 18),
    # the simulator and the planned converter: the driver's point plus time at offset 18
    'sim_with_time': ([('x', 0, *F32), ('y', 4, *F32), ('z', 8, *F32), ('intensity', 12, *F32),
                       ('tag', 16, *U8), ('line', 17, *U8), ('time', 18, *F32)], 22),
    # a plain aligned cloud
    'aligned_xyzi': ([('x', 0, *F32), ('y', 4, *F32), ('z', 8, *F32),
                      ('intensity', 12, *F32)], 16),
}


def wall_points():
    """A wall 4 m in front of a sensor: 17 x 5 points, 0.25 m / 0.3 m apart (one point per
    voxel; at most 51 points at one height over all three LiDARs, under the ground filter's
    minimum)."""
    y, z = np.meshgrid(np.arange(-2.0, 2.01, 0.25), np.arange(-0.3, 0.91, 0.3))
    return np.column_stack([np.full(y.size, 4.0), y.ravel(), z.ravel()])


def nearest_wall_m():
    """Horizontal distance from the target frame's origin to the nearest wall point."""
    walls = wall_points()
    nearest = math.inf
    for _, _, (mx, my, _, yaw) in LIDARS:
        x = mx + math.cos(yaw) * walls[:, 0] - math.sin(yaw) * walls[:, 1]
        y = my + math.sin(yaw) * walls[:, 0] + math.cos(yaw) * walls[:, 1]
        nearest = min(nearest, float(np.hypot(x, y).min()))
    return nearest


def make_cloud(xyz, layout, frame_id, stamp):
    """PointCloud2 of these points in the named layout."""
    fields, step = LAYOUTS[layout]
    dtype = np.dtype({'names': [f[0] for f in fields], 'formats': [f[3] for f in fields],
                      'offsets': [f[1] for f in fields], 'itemsize': step})
    data = np.zeros(len(xyz), dtype=dtype)
    data['x'], data['y'], data['z'] = xyz.T
    data['intensity'] = 50.0
    if 'time' in data.dtype.names:
        data['time'] = np.linspace(0.0, 0.1, len(xyz), endpoint=False)
    msg = PointCloud2()
    msg.header.frame_id, msg.header.stamp = frame_id, stamp
    msg.height, msg.width = 1, len(xyz)
    msg.fields = [PointField(name=f[0], offset=f[1], datatype=f[2], count=1) for f in fields]
    msg.is_bigendian, msg.point_step, msg.row_step = False, step, step * len(xyz)
    msg.is_dense = True
    msg.data = data.tobytes()
    return msg


@pytest.mark.launch_test
def generate_test_description():
    pkg = get_package_share_directory('ros2_laser_scan_merger')
    merge = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(pkg, 'launch', 'mara_lidar_merge.launch.py')))
    mounts = [launch_ros.actions.Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', str(x), '--y', str(y), '--z', str(z), '--yaw', str(yaw),
                   '--frame-id', TARGET_FRAME, '--child-frame-id', frame])
        for _, frame, (x, y, z, yaw) in LIDARS]
    return launch.LaunchDescription([merge, *mounts, launch_testing.actions.ReadyToTest()])


class LayoutTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('merger_layout_test')
        cls.scans = []
        # the scan node publishes best effort: a reliable subscriber would get nothing
        cls.node.create_subscription(LaserScan, SCAN_TOPIC, cls.scans.append,
                                     qos_profile_sensor_data)
        cls.publishers = [cls.node.create_publisher(PointCloud2, topic, 10)
                          for topic, _, _ in LIDARS]

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def merged_scan(self, layout, stamp_sec, timeout_s=30.0):
        """Ranges of the merged scan of the walls sent in this layout, stamped stamp_sec."""
        stamp = Time(sec=stamp_sec)
        points = np.vstack([wall_points(), NO_RETURNS])
        clouds = [make_cloud(points, layout, frame, stamp) for _, frame, _ in LIDARS]
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            for publisher, cloud in zip(self.publishers, clouds):
                publisher.publish(cloud)
            stop = time.monotonic() + 0.3
            while time.monotonic() < stop:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            for scan in self.scans:
                if scan.header.stamp.sec == stamp_sec:
                    return scan
        self.fail(f'no merged scan for layout {layout} within {timeout_s} s')

    def test_same_scan_for_every_layout(self):
        now = int(self.node.get_clock().now().nanoseconds * 1e-9)
        scans = {layout: self.merged_scan(layout, now + i)
                 for i, layout in enumerate(LAYOUTS)}
        reference = scans['driver_xfer0']
        ranges = np.array(reference.ranges)
        seen = ranges < reference.range_max          # beams that hit a wall
        self.assertGreater(seen.sum(), 20, 'the walls must be in the scan')
        # nothing closer than the walls: the no-return points on the LiDARs were cropped away
        # (comparing the layouts alone would not show it, they would all keep them).
        # 1 cm of slack for float rounding.
        self.assertGreaterEqual(ranges[seen].min(), nearest_wall_m() - 0.01,
                                'a no-return point (0, 0, 0) is in the scan')
        for layout, scan in scans.items():
            other = np.array(scan.ranges)
            # the same beams hit a wall, at the same range up to float rounding (the last bit of
            # a float32 range, under a micrometre, can differ between runs)
            np.testing.assert_array_equal(other < scan.range_max, seen, err_msg=layout)
            np.testing.assert_allclose(other, ranges, rtol=0.0, atol=1e-5, err_msg=layout)
            self.assertEqual(scan.header.frame_id, reference.header.frame_id)
