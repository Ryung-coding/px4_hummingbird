#!/usr/bin/env python3
"""Accumulate depth points in Gazebo odometry coordinates for RViz."""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from tf2_sensor_msgs import transform_points


class DepthScan(Node):
    def __init__(self):
        super().__init__('depth_scan')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cells = {}
        self.pending_cloud = None
        self.scan_pub = self.create_publisher(PointCloud2, '/exploration/depth_scan', 10)
        self.create_subscription(PointCloud2, '/rgbd_camera/points', self.cloud_cb, qos_profile_sensor_data)
        self.create_timer(0.2, self.accumulate_cloud)
        self.create_timer(2.0, self.publish_scan)

    def cloud_cb(self, msg):
        if self.pending_cloud is None:
            self.pending_cloud = msg

    def accumulate_cloud(self):
        msg = self.pending_cloud
        if msg is None:
            return
        stamp = Time.from_msg(msg.header.stamp, clock_type=self.get_clock().clock_type)
        try:
            tf = self.tf_buffer.lookup_transform('odom', msg.header.frame_id, stamp)
        except TransformException:
            if (self.get_clock().now() - stamp).nanoseconds > 1_000_000_000:
                self.pending_cloud = None
            return
        self.pending_cloud = None
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)[::24]
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        xyz = xyz[(np.linalg.norm(xyz, axis=1) > 0.3) & (np.linalg.norm(xyz, axis=1) < 6.0)]
        if len(xyz) == 0:
            return
        world = transform_points(xyz, tf.transform)
        keys = np.floor(world / 0.10).astype(np.int32)
        for key, point in zip(map(tuple, keys), world):
            self.cells[key] = tuple(float(value) for value in point)
        while len(self.cells) > 100_000:
            self.cells.pop(next(iter(self.cells)))

    def publish_scan(self):
        if not self.cells or not self.scan_pub.get_subscription_count():
            return
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id='odom')
        self.scan_pub.publish(point_cloud2.create_cloud_xyz32(header, list(self.cells.values())))


def main():
    rclpy.init()
    node = DepthScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
