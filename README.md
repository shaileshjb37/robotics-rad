# Robotics Application Developer Assignment

ROS 2 Lyrical Python prototype using MQTT, simulated vision, dynamic IODD parsing, and a pick-and-place workflow coordinator.

## Components
- vision_publisher_node.py: publishes simulated object poses, confidence, validity and TF.
- iodd_parser.py: reads IODD XML dynamically.
- gripper_iodd_node.py: handles MQTT gripper commands and status.
- pick_place_node.py: coordinates detection checks, grip verification and retry handling.

## Build
```powershell
docker build -t robotics-rad:latest .
```

## Run
```powershell
docker compose up -d
```

The Compose setup starts Mosquitto and the gripper node. Vision and coordinator are started separately.

## MQTT topics
- rad/gripper/command
- rad/gripper/parameter/set
- rad/gripper/status

Example commands: { command: close } and { command: open }.

## IODD
Gripping Force: index 64, read/write, default 50. Cycle Counter: index 65, read-only. Process data and parameter details are parsed from the supplied XML.

## Verification
MQTT open/close, gripper status, vision publishing, TF output and coordinator workflow were tested in the development container.

## Known limitations
The current coordinator models pick-and-place stages but does not execute UR5e robot motion or MoveIt trajectories. Vision and TF values are simulated. This is a prototype, not a completed physical or Gazebo robot demonstration.

