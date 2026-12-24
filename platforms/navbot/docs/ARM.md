# OpenManipulator-X arm (navbot-arm)

The arm is a separate, optional service (`navbot-arm:jazzy`, compose profile
`arm`). It does not touch the navbot image, navigation containers, or boot
profile; start it on demand.

## Hardware

- OpenManipulator-X, 5× DYNAMIXEL on a shared TTL half-duplex bus; **12 V**
  external supply (common GND), FT232H USB adapter (`0403:6014`).
- Detected IDs (non-stock mix, adapted in our xacros):

| ID | Model | Role |
|----|-------|------|
| 10 | XL430-W250 | joint1 (base yaw) |
| 11 | XM430-W350 | joint2 (shoulder) |
| 12 | XL430-W250 | joint3 |
| 13 | XL430-W250 | joint4 |
| 14 | XL430-W250 | gripper |

- Protocol 2.0, **1,000,000 baud** on all five; all firmware 49.
- XL430 lacks Current Limit / Goal Current / Present Current; a config uses
  Operating Mode 3 for the gripper (position control) and `Present Load` for
  effort.

## Calibration encoded in the local xacros

`platforms/navbot/arm/open_manipulator_x_position_local*.ros2_control.xacro` are copied into
`open_manipulator_description/ros2_control/` at image build.

- URDF zero pose: base facing +x, upper arm vertical up, forearm horizontal
  forward, gripper in line.
- **ID12 / joint3**: horn mounted ~86.75° from reference (raw 1061 at zero) →
  unit-info offset `-1.6275536159466653 rad`.
- **ID10 / joint1 yaw**: zero is 180° from original to avoid harness strain;
  desired zero is raw tick 30 (single-turn) → unit-info offset `-0.0460194 rad`.
  Caveat: raw 30 is near the 0/4095 boundary; use Operating Mode 4 if yaw must
  cross that boundary.
- **ID14 / gripper**: prismatic unit info, closed ≈ raw 1456 → `-0.0104 m`.
- Passive variant: same file with `Torque Enable=0` per gpio (torque stays off).

## Host udev

`platforms/navbot/scripts/install_udev.sh` installs `platforms/navbot/scripts/udev/openmanipulator.rules`:

- `/dev/openmanipulator` symlink for FT232H `0403:6014`;
- `latency_timer=1` on the usb-serial port (needed for 100 Hz control);
- device mode 0666 (matches lidar/imu rules).

Check: `ls -l /dev/openmanipulator` and
`cat /sys/bus/usb-serial/devices/ttyUSB*/latency_timer`.

## Run (headless)

```bash
cd ~/navbot_docker
./nb build arm
./nb --profile arm up -d arm
./nb logs -f --tail=50 arm
```

- Default active xacro enables torque at launch and holds the present pose
  (`init_position:=false`, no RViz). `stop_signal: SIGINT` + grace period lets
  deactivation write Torque OFF on `./nb stop arm`.
- Torque-off / hand-move mode: set
  `NAVBOT_ARM_CONTROL_TYPE=open_manipulator_x_position_local_passive` in `.env`
  and recreate:
  `./nb --profile arm up -d --force-recreate arm`.
- Port override: `NAVBOT_ARM_PORT` (default `/dev/openmanipulator`).
- Boot: `platforms/navbot/scripts/navbot-arm.service` (enabled on the host) waits briefly for
  `/dev/openmanipulator` and starts `./nb --profile arm up -d arm`
  only when the USB bridge is present; otherwise it skips cleanly. Start/stop
  manually with the compose commands above or `systemctl`.
- HTTP API (through `navbot-agent`, full reference in `docs/API.md`):
  `GET /api/v1/arm` returns availability, joint positions
  (`joints`/`positions`), raw `efforts` (DYNAMIXEL Present Load), soft limits
  and gripper state/result (`stalled`, `reached_goal`, `effort`);
  `POST /api/v1/arm/joints` with `{"positions": [j1, j2, j3, j4]}` publishes a
  one-point `JointTrajectory` on `/arm_controller/joint_trajectory` (for VR /
  streaming position updates); `POST /api/v1/arm/gripper` with
  `{"position": <m>, "max_effort": 10}` sends a `GripperCommand` action goal.
  Requests are rejected with 503 when the arm container is not running.

## Deployment on navbot (radxa-cubie-a7s)

- Host: `radxa@radxa-cubie-a7s.home.arpa` (10.10.0.75), aarch64 Debian 11,
  repo `/home/radxa/navbot_docker` on branch `feature/robot-arm`.
- Built `navbot-arm:jazzy` on the host; verified passive start, active start
  (Torque ON), `/joint_states` + `/dxl_state`, and clean `./nb stop`
  (SIGINT → Torque OFF, exit 0). `/dev/openmanipulator -> ttyUSB2`,
  `latency_timer=1`.
- Service is manual/`restart: "no"`; `navbot-arm.service` enables it at boot
  only if `dev/openmanipulator` exists. At 100 Hz it logs some overrun
  warnings while navbot is loaded (host load ~5) — still functional; lower the
  controller rate if it becomes an issue.
- Future direction: Oculus Quest teleoperation (VR controller → arm commands);
  not implemented yet.

### Inspect / control from inside the container

```bash
docker exec -it navbot-arm bash
source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
ros2 topic echo /dynamixel_hardware_interface/dxl_state --once
```

From inside a robot container (DDS is localhost-only: `ROS_DOMAIN_ID=0`,
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_LOCALHOST_ONLY=1`,
`rmw_fastrtps_cpp`; `docker exec -it navbot-arm bash` and source `/opt/ros/jazzy/setup.bash`):

```bash
# arm trajectory (radians) — example: hold current zero pose
ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint1, joint2, joint3, joint4],
     points: [{positions: [0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 2}}]}}"

# gripper (metres; URDF limits -0.011 .. 0.02, closed is ~-0.010)
ros2 action send_goal /gripper_controller/gripper_cmd \
  control_msgs/action/GripperCommand \
  "{command: {position: 0.0, max_effort: 10.0}}"
```

Keyboard teleop over SSH (active mode): inside the container run
`ros2 run open_manipulator_teleop open_manipulator_x_teleop` — keys
`1/q, 2/w, 3/e, 4/r` joints 1–4, `o/p` gripper, ESC quit. (Upstream teleop's
gripper feedback looks for a different joint name; gripper position starts at 0.)

## Notes / gotchas

- Only one process can own `/dev/openmanipulator`; stop the arm service before
  using Dynamixel Wizard/SDK on the host.
- Do not background/nohup the launch inside a container: SIGINT is ignored in
  background shells and torque can stay enabled. Use the compose service
  (stop_signal SIGINT) or foreground Ctrl-C.
- Shutdown log lines `controller_manager.pal_statistics ...` are harmless.
- Full hardware/servo notes live in the Obsidian note
  `personal/navbot+/OpenManipulator-X arm and servos.md`.
