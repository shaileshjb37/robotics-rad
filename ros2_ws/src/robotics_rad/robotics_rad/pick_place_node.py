import json
import math
import time

import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32, Bool, String
from tf2_ros import Buffer, TransformListener


class PickPlaceNode(Node):
    def __init__(self):
        super().__init__("pick_place_node")

        self.declare_parameter("mqtt_host", "mosquitto")
        self.declare_parameter("mqtt_port", 1883)
        self.declare_parameter("min_confidence", 0.70)

        self.pose = None
        self.confidence = 0.0
        self.valid = False
        self.gripper_status = {}
        self.stage = "WAITING_FOR_VISION"
        self.retry_count = 0
        self.stage_started = time.monotonic()
        self.sequence_started = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            PoseStamped, "/vision/object_pose", self.pose_callback, 10)
        self.create_subscription(
            Float32, "/vision/confidence", self.confidence_callback, 10)
        self.create_subscription(
            Bool, "/vision/valid", self.valid_callback, 10)

        self.status_pub = self.create_publisher(
            String, "/pick_place/status", 10)

        self.mqtt_client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id="rad_pick_place")
        self.mqtt_client.on_connect = self.on_connect
        self.mqtt_client.on_message = self.on_message

        host = self.get_parameter("mqtt_host").value
        port = self.get_parameter("mqtt_port").value
        self.mqtt_client.connect(host, port, 60)
        self.mqtt_client.loop_start()

        self.timer = self.create_timer(0.2, self.control_loop)
        self.get_logger().info("Pick-and-place coordinator started.")

    def on_connect(self, client, userdata, flags, reason_code, properties):
        self.get_logger().info("Coordinator connected to MQTT.")
        client.subscribe("rad/gripper/status")

    def on_message(self, client, userdata, message):
        try:
            self.gripper_status = json.loads(
                message.payload.decode("utf-8"))
        except (ValueError, UnicodeDecodeError):
            self.get_logger().error("Invalid gripper status message.")

    def pose_callback(self, msg):
        self.pose = msg

    def confidence_callback(self, msg):
        self.confidence = float(msg.data)

    def valid_callback(self, msg):
        self.valid = bool(msg.data)

    def publish_status(self, message):
        output = String()
        output.data = message
        self.status_pub.publish(output)
        self.get_logger().info(message)

    def command_gripper(self, command):
        payload = json.dumps({"command": command})
        self.mqtt_client.publish("rad/gripper/command", payload)

    def transform_to_base(self, pose):
        transform = self.tf_buffer.lookup_transform(
            "base_link", pose.header.frame_id, Time())

        t = transform.transform.translation
        q = transform.transform.rotation

        x = pose.pose.position.x
        y = pose.pose.position.y
        z = pose.pose.position.z

        # Rotate the point using the TF quaternion, then translate it.
        tx = 2.0 * (q.y * z - q.z * y)
        ty = 2.0 * (q.z * x - q.x * z)
        tz = 2.0 * (q.x * y - q.y * x)

        rx = x + q.w * tx + (q.y * tz - q.z * ty)
        ry = y + q.w * ty + (q.z * tx - q.x * tz)
        rz = z + q.w * tz + (q.x * ty - q.y * tx)

        return rx + t.x, ry + t.y, rz + t.z

    def set_stage(self, stage):
        self.stage = stage
        self.stage_started = time.monotonic()
        self.publish_status("Stage: " + stage)

    def control_loop(self):
        if self.stage == "WAITING_FOR_VISION":
            if self.pose is None:
                return
            if not self.valid:
                return
            if self.confidence < self.get_parameter(
                    "min_confidence").value:
                return

            try:
                x, y, z = self.transform_to_base(self.pose)
            except Exception as exc:
                self.get_logger().warning(
                    "Waiting for camera-to-base TF: " + str(exc))
                return

            # Conservative demonstration workspace bounds.
            if not (0.20 <= x <= 0.80 and
                    -0.50 <= y <= 0.50 and
                    0.05 <= z <= 0.80):
                self.publish_status("Rejected: object outside workspace.")
                self.pose = None
                return

            self.object_position = (x, y, z)
            self.publish_status(
                f"Accepted object in base_link: "
                f"x={x:.3f}, y={y:.3f}, z={z:.3f}")

            self.sequence_started = True
            self.set_stage("HOME")
            return

        # These are coordinator states, not physical robot movements.
        # A MoveIt/robot controller is not installed in this image.
        if self.stage == "HOME":
            self.set_stage("PRE_GRASP")
        elif self.stage == "PRE_GRASP":
            self.set_stage("GRASP")
        elif self.stage == "GRASP":
            self.command_gripper("close")
            self.set_stage("VERIFY_GRIP")
        elif self.stage == "VERIFY_GRIP":
            if self.gripper_status.get("statuses", {}).get(
                    "part_gripped", False):
                self.set_stage("LIFT")
            elif time.monotonic() - self.stage_started > 3.0:
                if self.retry_count < 1:
                    self.retry_count += 1
                    self.command_gripper("open")
                    self.set_stage("RETRY_OPEN")
                else:
                    self.command_gripper("open")
                    self.set_stage("ABORTED_MISSED_GRASP")
        elif self.stage == "RETRY_OPEN":
            if self.gripper_status.get("statuses", {}).get(
                    "gripper_open", False):
                self.set_stage("RETRY_GRASP")
        elif self.stage == "RETRY_GRASP":
            self.command_gripper("close")
            self.set_stage("VERIFY_GRIP")
        elif self.stage == "LIFT":
            self.set_stage("PLACE")
        elif self.stage == "PLACE":
            self.command_gripper("open")
            self.set_stage("VERIFY_RELEASE")
        elif self.stage == "VERIFY_RELEASE":
            if self.gripper_status.get("statuses", {}).get(
                    "gripper_open", False):
                self.set_stage("RETREAT")
        elif self.stage == "RETREAT":
            self.set_stage("COMPLETED")
            self.publish_status(
                "Coordinator sequence completed. "
                "Robot waypoint motion was not executed.")
        elif self.stage in ("COMPLETED", "ABORTED_MISSED_GRASP"):
            return

    def destroy_node(self):
        self.mqtt_client.loop_stop()
        self.mqtt_client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
