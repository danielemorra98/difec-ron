#!/usr/bin/env python3
"""Anchor UAV 1's TF tree to ground truth for the optional RViz view."""

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


class FormationViewTransform(Node):
    def __init__(self):
        super().__init__('rviz_formation_tf')
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(
            Odometry, '/multirotor_simulator/uav1/odom', self.publish_transform,
            qos_profile_sensor_data,
        )

    def publish_transform(self, odometry):
        pose = odometry.pose.pose
        transform = TransformStamped()
        transform.header = odometry.header
        transform.child_frame_id = 'uav1/fcu'
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation = pose.orientation
        self.broadcaster.sendTransform(transform)


def main():
    rclpy.init()
    node = FormationViewTransform()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
