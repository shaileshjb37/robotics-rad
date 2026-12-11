
"""MQTT bridge for the IODD-based simulated gripper."""

import json
import threading

import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node

from .iodd_parser import IODDParser


class GripperIODDNode(Node):

    def __init__(self):
        super().__init__("gripper_iodd_node")

        self.declare_parameter(
            "iodd_path",
            "/workspace/config/TwoGrip-TG200-IODD1.1.xml"
        )
        self.declare_parameter("mqtt_host", "mosquitto")
        self.declare_parameter("mqtt_port", 1883)
        self.declare_parameter("settle_seconds", 1.0)
        self.declare_parameter("simulate_part_present", True)

        xml_path = self.get_parameter("iodd_path").value
        self.mqtt_host = self.get_parameter("mqtt_host").value
        self.mqtt_port = self.get_parameter("mqtt_port").value
        self.settle_seconds = self.get_parameter("settle_seconds").value
        self.part_present = self.get_parameter(
            "simulate_part_present"
        ).value

        # Read all bit offsets and parameters from the IODD XML.
        self.iodd = IODDParser(xml_path)
        self.mapping = self.iodd.summary()

        self.commands = self.mapping["commands"]
        self.statuses = self.mapping["statuses"]
        self.parameters = self.mapping["parameters"]

        self.close_bit = self._find_bit(self.commands, "close")
        self.open_bit = self._find_bit(self.commands, "open")
        self.part_bit = self._find_bit(self.statuses, "part gripped")
        self.open_status_bit = self._find_bit(
            self.statuses, "fully open"
        )
        self.closed_status_bit = self._find_bit(
            self.statuses, "fully closed"
        )

        self.gripping_force = 50
        self.cycle_counter = 0
        self.is_open = True
        self.is_closed = False
        self.part_gripped = False
        self.busy = False

        self.client = mqtt.Client(
            client_id="rad_gripper_bridge"
        )
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

        self.get_logger().info(
            "Connecting to MQTT broker: "
            f"{self.mqtt_host}:{self.mqtt_port}"
        )

        self.client.connect(
            self.mqtt_host,
            int(self.mqtt_port),
            keepalive=60
        )
        self.client.loop_start()

        self.get_logger().info(
            "Gripper IODD node started successfully."
        )

    @staticmethod
    def _find_bit(mapping, keyword):
        """Find a bit offset using its XML-derived text label."""
        for name, offset in mapping.items():
            if keyword in name.lower():
                return offset

        raise ValueError(
            f"Could not find '{keyword}' in IODD mapping: {mapping}"
        )

    def on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self.get_logger().info("Connected to MQTT broker.")
            client.subscribe("rad/gripper/command")
            client.subscribe("rad/gripper/parameter/set")
            self.publish_status()
        else:
            self.get_logger().error(
                f"MQTT connection failed with code {rc}"
            )

    def on_message(self, client, userdata, message):
        try:
            payload = json.loads(message.payload.decode("utf-8"))

            if message.topic == "rad/gripper/command":
                self.handle_command(payload)

            elif message.topic == "rad/gripper/parameter/set":
                self.handle_parameter_set(payload)

        except Exception as error:
            self.get_logger().error(
                f"Invalid MQTT message: {error}"
            )

    def handle_command(self, payload):
        """Accept a close/open command or raw process-data bits."""

        if "command" in payload:
            command = payload["command"].lower()

            if command not in ("close", "open"):
                raise ValueError("Command must be close or open.")

            close_requested = command == "close"
            open_requested = command == "open"

        elif "process_data_out" in payload:
            process_data = int(payload["process_data_out"])

            close_requested = bool(
                process_data & (1 << self.close_bit)
            )
            open_requested = bool(
                process_data & (1 << self.open_bit)
            )

        else:
            raise ValueError(
                "Expected 'command' or 'process_data_out'."
            )

        if close_requested and open_requested:
            raise ValueError(
                "Conflicting close and open commands rejected."
            )

        if not close_requested and not open_requested:
            raise ValueError("No valid gripper command was set.")

        if self.busy:
            self.get_logger().warning(
                "Gripper is busy; command ignored."
            )
            return

        self.busy = True

        action = "close" if close_requested else "open"
        self.get_logger().info(
            f"Received gripper command: {action}"
        )

        timer = threading.Timer(
            float(self.settle_seconds),
            self.finish_command,
            args=[action]
        )
        timer.daemon = True
        timer.start()

    def finish_command(self, action):
        """Update simulated process data after settling."""

        if action == "close":
            self.is_open = False
            self.is_closed = True
            self.part_gripped = bool(self.part_present)

            if self.part_gripped:
                self.cycle_counter += 1

        else:
            self.is_open = True
            self.is_closed = False
            self.part_gripped = False

        self.busy = False
        self.publish_status()

        self.get_logger().info(
            f"Gripper action completed: {action}; "
            f"part_gripped={self.part_gripped}"
        )

    def handle_parameter_set(self, payload):
        """Validate parameter writes against IODD access rights."""

        index = int(payload["index"])
        value = int(payload["value"])

        parameter = next(
            (
                item for item in self.parameters.values()
                if item["index"] == index
            ),
            None
        )

        if parameter is None:
            raise ValueError(f"Unknown IODD parameter index: {index}")

        if parameter["access"] not in ("rw", "wo"):
            raise PermissionError(
                f"Parameter index {index} is not writable."
            )

        if index == self.parameters[
            "Gripping Force (%)"
        ]["index"]:
            if not 0 <= value <= 100:
                raise ValueError(
                    "Gripping force must be between 0 and 100."
                )
            self.gripping_force = value

        self.client.publish(
            "rad/gripper/parameter/response",
            json.dumps({
                "index": index,
                "value": value,
                "success": True
            })
        )

    def publish_status(self):
        """Encode simulated statuses using XML-derived bit offsets."""

        process_data_in = 0

        if self.part_gripped:
            process_data_in |= 1 << self.part_bit

        if self.is_open:
            process_data_in |= 1 << self.open_status_bit

        if self.is_closed:
            process_data_in |= 1 << self.closed_status_bit

        status = {
            "process_data_in": process_data_in,
            "statuses": {
                "part_gripped": self.part_gripped,
                "gripper_open": self.is_open,
                "gripper_closed": self.is_closed
            },
            "gripping_force": self.gripping_force,
            "cycle_counter": self.cycle_counter,
            "busy": self.busy
        }

        self.client.publish(
            "rad/gripper/status",
            json.dumps(status),
            qos=1,
            retain=True
        )

    def destroy_node(self):
        self.get_logger().info(
            "Shutting down gripper MQTT bridge."
        )
        self.client.loop_stop()
        self.client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = GripperIODDNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as error:
        print(f"Gripper node failed: {error}")
    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
