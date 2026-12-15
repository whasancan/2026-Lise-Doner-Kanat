# Architecture: Liseler Arasi Doner Kanat workspace

This document records the architecture contract for `/home/hasancan/Desktop/lise`. It covers the TÜBİTAK 2026 Liseler Arası İHA Yarışması Döner Kanat category on ArduPilot (`ArduCopter 4.5`) and CubePilot Cube Orange+ (`CubeOrangePlus`).

## System boundaries

The workspace isolates all competition software inside `/home/hasancan/Desktop/lise`. It leaves `~/PX4-Autopilot`, `~/hvl_ws`, `~/detect_ws`, `~/.bashrc`, and the system Python installation unchanged.

1. `third_party/ardupilot` runs `ArduCopter 4.5` SITL (`build/sitl/bin/arducopter`) inside `third_party/.venv_ardupilot`.
2. `third_party/ardupilot_gazebo` provides `libArduPilotPlugin.so` for Gazebo Sim 8.14.0 (Harmonic).
3. `scripts/env.sh` sources `/opt/ros/humble/setup.bash`, `~/ros_gz_ws/install/setup.bash`, and `install/setup.bash` in that order. It keeps `.venv_ardupilot` off `PATH` so ROS 2 nodes and `cv_bridge` use system Python 3.10.

## Hardware and competition invariants

Every module enforces the following rules from `2026_İHA_Yarışmaları_Şartnamesi_TR_VBU_fNHq2.pdf` (V7):

* Flight controller target: Cube Orange+ running `CubeOrangePlus/arducopter.apj` (`ArduCopter 4.5`).
* Fail-safe rule: radio loss or operator abort enters controlled `LAND`. The software never commands `RTL`.
* Maximum takeoff weight: 4.0 kg including both payloads.
* Camera rule: one downward-facing camera only.
* Field geometry: 200 m by 300 m flight zone, 150 m spacing between Pole 1 and Pole 2, and a 30 m by 100 m scan zone.
* Target to payload mapping (fixed inverse-color contract):
	* Blue 2 m by 2 m square receives the red payload (servo channel 9, `/lise/payload_red/detach`).
	* Red 1 m by 1 m square receives the blue payload (servo channel 10, `/lise/payload_blue/detach`).
* Mission 1: unloaded autonomous takeoff, two figure-8 laps rounding Pole 1 and Pole 2 from the outside, finish-line crossing, and autonomous landing within 5 minutes.
* Mission 2: autonomous takeoff with two payloads, outside pass around Pole 2 before target lock, systematic scan of the 30 m by 100 m zone while rejecting fixed-wing circular targets (10 m and 2 m diameter), live labeled camera proof on the ground control station, order-independent delivery within 10 m resting radius, finish-line crossing, and autonomous landing within 10 minutes.

## Coordinate convention

All internal ROS 2 topics and pure Python modules use local ENU meters anchored at the takeoff point on the start/finish line:

* `+X` is East (meters).
* `+Y` is North (meters).
* `+Z` is Up (meters above takeoff).
* `yaw_enu_rad` is counter-clockwise from `+X` in `[-pi, pi]`.

`lise_flight_bridge/frames.py` is the only module that converts between ROS ENU and ArduPilot NED.

## Package ownership

| Package | Phase | Single owner of | Public ROS 2 interface |
| :--- | :--- | :--- | :--- |
| `lise_interfaces` | 1 | All message and service schemas | `VehicleState`, `SetpointCommand`, `TargetDetection`, `TargetMap`, `MissionStatus`, `ArmTakeoff`, `StartMission`, `AbortMission`, `DropPayload` |
| `lise_sim` | 1 | Malatya runway SDF, `iris_lise_drop` model, physical payloads, target randomizer, score evaluator | Gazebo Harmonic world `malatya_field`, camera bridge, payload detach and odometry topics |
| `lise_flight_bridge` | 1 | Single `pymavlink` link to ArduCopter, ENU/NED conversion, `GUIDED`/`LAND` mode control, `DO_SET_SERVO` and sim detach | Publishes `/flight/state`; subscribes `/flight/setpoint_cmd`; serves `/flight/arm_takeoff`, `/flight/abort`, `/flight/drop_payload` |
| `lise_vision` | 2 | Downward-camera square detection, circle distractor rejection, ground projection, labeled GCS stream | Subscribes `/camera/image_raw`, `/camera/camera_info`, `/flight/state`; publishes `/vision/detections`, `/vision/target_map`, `/vision/annotated_image` |
| `lise_mission` | 2 | Field geometry, figure-8 and lawnmower planners, Mission 1 and Mission 2 FSM | Subscribes `/flight/state`, `/vision/target_map`; publishes `/flight/setpoint_cmd`, `/mission/status`; serves `/mission/start` |
| `lise_gcs` | 2 | Live labeled camera proof for judges, 2D runway map, rapid field YAML editor | Displays `/vision/annotated_image`, `/flight/state`, `/mission/status`; calls `/mission/start`, `/flight/abort` |

## Real-hardware transition

Switching from SITL to Cube Orange+ changes only launch parameters on `mavlink_bridge_node`:

* Set `connection_url` from `tcp:127.0.0.1:5760` (or `udp:127.0.0.1:14550`) to `/dev/ttyACM0` or `/dev/ttyTHS1` with `baud:=921600`.
* Set `sim_mode:=false` so `DropPayload` drives `MAV_CMD_DO_SET_SERVO` without publishing Gazebo detach topics.

## Accepted deviations

None yet. Record any approved contract change and its approver in this section before closing an implementation phase.
