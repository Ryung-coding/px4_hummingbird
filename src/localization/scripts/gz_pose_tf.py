#!/usr/bin/env python3
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class GazeboPoseTf(Node):
    def __init__(self):
        super().__init__('gz_pose_tf')
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.pose_publisher = self.create_publisher(PoseStamped, '/localization/pose', 10)
        self.create_subscription(
            PoseStamped, '/model/hummingbird_0/pose', self.pose_callback, qos_profile_sensor_data
        )

        camera = TransformStamped()
        camera.header.frame_id = 'base_link'
        camera.child_frame_id = 'hummingbird_0/base_link/rgbd_camera'
        camera.transform.translation.x = 0.20  # 카메라 전방 오프셋 [m]
        camera.transform.translation.z = 0.05  # 카메라 상방 오프셋 [m]
        camera.transform.rotation.w = 1.0
        self.static_broadcaster.sendTransform(camera)

    def pose_callback(self, message):
        message.header.frame_id = 'odom'
        transform = TransformStamped()
        transform.header = message.header
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = message.pose.position.x
        transform.transform.translation.y = message.pose.position.y
        transform.transform.translation.z = message.pose.position.z
        transform.transform.rotation = message.pose.orientation
        self.tf_broadcaster.sendTransform(transform)
        self.pose_publisher.publish(message)


def main():
    rclpy.init()
    node = GazeboPoseTf()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
