
"""Simulated camera vision publisher for the RAD assignment."""

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import Float32, Bool
from tf2_ros import TransformBroadcaster


class VisionPublisherNode(Node):

    def __init__(self):
        super().__init__("vision_publisher_node")

        # Simulated object detection parameters
        self.declare_parameter("confidence", 0.95)
        self.declare_parameter("object_x", 0.40)
        self.declare_parameter("object_y", 0.10)
        self.declare_parameter("object_z", 0.15)

        self.confidence = float(
            self.get_parameter("confidence").value
        )

        self.object_x = float(
            self.get_parameter("object_x").value
        )
        self.object_y = float(
            self.get_parameter("object_y").value
        )
        self.object_z = float(
            self.get_parameter("object_z").value
        )

        # Publishers
        self.pose_pub = self.create_publisher(
            PoseStamped,
            "/vision/object_pose",
            10
        )

        self.confidence_pub = self.create_publisher(
            Float32,
            "/vision/confidence",
            10
        )

        self.validity_pub = self.create_publisher(
            Bool,
            "/vision/valid",
            10
        )

        self.tf_broadcaster = TransformBroadcaster(self)

        # Publish at 5 Hz
        self.timer = self.create_timer(
            0.2,
            self.publish_detection
        )

        self.get_logger().info(
            "Vision Publisher Node started."
        )

    def publish_detection(self):

        timestamp = self.get_clock().now().to_msg()

        # Object pose in camera frame
        pose = PoseStamped()
        pose.header.stamp = timestamp
        pose.header.frame_id = "camera_frame"

        pose.pose.position.x = self.object_x
        pose.pose.position.y = self.object_y
        pose.pose.position.z = self.object_z

        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = 0.0
        pose.pose.orientation.w = 1.0

        self.pose_pub.publish(pose)

        # Detection confidence
        confidence_msg = Float32()
        confidence_msg.data = self.confidence
        self.confidence_pub.publish(confidence_msg)

        # Detection validity
        valid_msg = Bool()
        valid_msg.data = self.confidence >= 0.70
        self.validity_pub.publish(valid_msg)

        # Simulated camera-to-robot-base transform
        transform = TransformStamped()
        transform.header.stamp = timestamp
        transform.header.frame_id = "base_link"
        transform.child_frame_id = "camera_frame"

        transform.transform.translation.x = 0.0
        transform.transform.translation.y = 0.0
        transform.transform.translation.z = 0.5

        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = 0.0
        transform.transform.rotation.w = 1.0

        self.tf_broadcaster.sendTransform(transform)

        self.get_logger().info(
            f"Object detected: "
            f"x={self.object_x:.2f}, "
            f"y={self.object_y:.2f}, "
            f"z={self.object_z:.2f}, "
            f"confidence={self.confidence:.2f}"
        )


def main(args=None):

    rclpy.init(args=args)

    node = VisionPublisherNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
