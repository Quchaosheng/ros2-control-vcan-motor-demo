# ros2-control-vcan-motor-demo

**English** | [简体中文](README.zh-CN.md)

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![License Apache 2.0](https://img.shields.io/badge/license-Apache--2.0-2C8EBB)
[![ROS 2 Humble CI](https://github.com/Quchaosheng/ros2-control-vcan-motor-demo/actions/workflows/ci.yml/badge.svg)](https://github.com/Quchaosheng/ros2-control-vcan-motor-demo/actions/workflows/ci.yml)

![Bench manual view of the ros2_control vcan virtual motor demo](docs/assets/readme/hero-bench-manual.svg)

A ROS 2 Humble differential-drive demo that runs a `ros2_control` hardware interface against two
virtual motors on SocketCAN. It is small enough to read end to end, but still covers the parts that
matter in a real driver: command and state interfaces, ACK tracking, encoder feedback, watchdogs,
safe stopping, receive filters, and deterministic CAN faults.

The live GitHub Actions badge above reports the ROS 2 Humble build and test workflow for this
repository. The project is licensed under [Apache-2.0](LICENSE).

## Demo

[![Recorded vcan DiffBot run with CAN and safety telemetry](docs/demo/vcan_diffbot_demo.gif)](docs/demo/vcan_diffbot_demo.mp4)

The recording shows a normal closed loop followed by a real one-sided feedback timeout and the
disabled zero commands used to stop both motors. [Open the full MP4](docs/demo/vcan_diffbot_demo.mp4).

## What is included

| Component | Role |
| --- | --- |
| `diff_drive_controller` | Converts robot velocity commands into left and right wheel commands |
| `CanMotorHardware` | Implements `hardware_interface::SystemInterface` over SocketCAN |
| `virtual_motor_node` | Simulates acceleration, encoder counts, ACKs, and watchdog stopping |
| `joint_state_broadcaster` | Publishes wheel position and velocity state |
| Fault injection | Adds repeatable loss, delay, malformed frames, and CAN error frames |
| Launch tests | Exercise the protocol and complete control loop on isolated `vcan` interfaces |

## Data flow

![Control path from cmd_vel through ros2_control and vcan to two virtual motors](docs/assets/readme/control-loop.svg)

Both endpoints use the `ros2_socketcan` C++ sender and receiver APIs directly. ROS topics are not
used as a bridge for CAN traffic.

## Quick start

### 1. Install dependencies

The tested environment is WSL2 with Ubuntu 22.04 and ROS 2 Humble installed at
`/opt/ros/humble`.

```bash
sudo apt-get update
sudo apt-get install -y \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-ros2-socketcan \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-launch-testing-ament-cmake \
  ros-humble-ament-cmake-gtest \
  ros-humble-ament-cmake-pytest \
  can-utils
```

### 2. Build

Run these commands from the repository root inside WSL:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select vcan_diffbot_demo
source install/setup.bash
```

### 3. Create the virtual CAN bus

```bash
bash src/vcan_diffbot_demo/scripts/setup_vcan.sh
```

The script creates `vcan0` if needed and brings it up. Run it again after the WSL virtual machine
restarts.

### 4. Launch the stack

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch vcan_diffbot_demo demo.launch.py
```

### Shared launch configuration

`can_interface` and all six configuration values are passed to the hardware through Xacro.
`can_interface`, `left_node_id`, `right_node_id`, and `encoder_counts_per_revolution` are also
passed directly to the virtual motor. The hardware carries `command_watchdog_ms` in every command
frame for the motor to enforce. `ack_timeout_ms` is the hardware-side deadline for command ACKs,
while `feedback_timeout_ms` remains the per-motor feedback deadline. Keep the corresponding
protocol values aligned with the physical controller when using hardware CAN.

| Launch argument | Default | Purpose |
| --- | ---: | --- |
| `can_interface` | `vcan0` | SocketCAN interface name |
| `left_node_id` | `1` | Left motor node ID |
| `right_node_id` | `2` | Right motor node ID |
| `encoder_counts_per_revolution` | `4096` | Encoder scaling used for wheel position |
| `command_watchdog_ms` | `200` | Motor-side command watchdog period |
| `ack_timeout_ms` | `200` | Hardware-side command ACK deadline |
| `feedback_timeout_ms` | `500` | Hardware-side per-motor feedback deadline |

### 5. Drive the robot

Open another WSL terminal:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic pub --rate 10 \
  /diffbot_base_controller/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  "{twist: {linear: {x: 0.3}, angular: {z: 0.2}}}"
```

Stop the publisher with `Ctrl+C`. The controller timeout and motor watchdog return both wheel
velocities to zero.

## Physical CAN / HIL

For a physical SocketCAN adapter, disable the virtual motor and point the launch at `can0`:

```bash
ros2 launch vcan_diffbot_demo demo.launch.py can_interface:=can0 start_virtual_motor:=false
```

The physical controller must implement this demo's CAN IDs and byte layouts. Follow the
[physical SocketCAN bring-up and safety guide](docs/hardware-can.md) before attempting motion.

## Inspect the demo

Check controller and robot state:

```bash
ros2 control list_controllers
ros2 topic echo /joint_states
ros2 topic echo /diffbot_base_controller/odom
ros2 topic echo /diagnostics
```

`/diagnostics` publishes one CAN-bus status and one status for each motor.

| Status | Fields to inspect |
| --- | --- |
| Bus | `can_interface`, `state`, `last_can_error`, `stop_reason`, `command_watchdog_ms`, `ack_timeout_ms`, `feedback_timeout_ms` |
| Motor | `node_id`, `feedback_age_ms`, `pending_ack_count`, `last_ack_status`, `wheel_velocity_rad_s`, `ack_timeout`, `feedback_timeout` |

Watch raw CAN traffic:

```bash
candump -L vcan0
```

Normal traffic contains the following identifiers:

| Direction | Left | Right | Payload |
| --- | ---: | ---: | --- |
| Hardware to motor | `0x101` | `0x102` | Velocity command |
| Motor to hardware | `0x181` | `0x182` | Encoder feedback |
| Motor to hardware | `0x281` | `0x282` | Command ACK |

## CAN protocol

Application data frames use classic 11-bit CAN identifiers, DLC 8, and little-endian multibyte
fields.

![Byte layout of command, feedback, and ACK CAN frames](docs/assets/readme/can-frame-layout.svg)

### Transport profiles

The classic profile above is the default and keeps working unchanged. An opt-in CAN-FD profile
carries a protocol version and a widened request identity. Select it with `transport:=canfd`; any
other value is rejected at startup rather than silently selecting a wire contract. Both the sender
and the receiver are opened for FD, and a socket opened for the wrong profile fails configuration.

| Property | `classic_can` (default) | `canfd` |
| --- | --- | --- |
| Version tag | none (no version field) | byte 1, currently `1` |
| Frame-type tag | none | byte 13: `0x01` command, `0x02` feedback, `0x03` ACK |
| Request identity | 8-bit sequence (byte 0) | byte 0 low byte plus a 32-bit command id (bytes 4-7) and node id (bytes 8-11) |
| Command length | DLC 8 | DLC 20 |
| Feedback length | DLC 8 | DLC 28 |
| ACK length | DLC 8 | DLC 16 |
| Extra fields | none | feedback timestamp (bytes 22-25), widened 16-bit status (bytes 14-15) |
| Reserved | bytes 6-7 zero | trailing bytes zero |

FD payload lengths follow ISO 11898-1: only lengths the data phase can carry are accepted, and
without bit-rate switching the minimum is 12 bytes. Version mismatch, frame-type mismatch, an
illegal length, and dirty reserved bytes are all rejected. Because the classic profile has no
version field, an FD frame never decodes as classic and vice versa.

`canfd` reports a version of `1`; a peer speaking a different version is refused rather than
guessed at. The transported payloads are the same application fields as classic, so no physical
throughput or latency improvement is claimed by this profile.

### Velocity command

| Byte | Field |
| ---: | --- |
| 0 | Sequence number |
| 1 | Flags, bit 0 enables the motor |
| 2-3 | Target velocity in signed milliradians per second |
| 4-5 | Command watchdog in milliseconds |
| 6-7 | Reserved, must be zero |

### Encoder feedback

| Byte | Field |
| ---: | --- |
| 0 | Last accepted command sequence |
| 1 | Status bits: enabled, watchdog stopped, protocol fault |
| 2-3 | Measured velocity in signed milliradians per second |
| 4-7 | Signed encoder count |

### ACK

| Byte | Field |
| ---: | --- |
| 0 | Command sequence |
| 1 | Result: `0` accepted, `1` invalid DLC, `2` invalid reserved bytes |
| 2-7 | Reserved, must be zero |

The hardware tracks commands until matching ACKs arrive. A rejected, unexpected, or missing ACK
faults the hardware and sends disabled zero commands to both motors. Feedback loss on either motor
uses the same safe-stop path.

### Outstanding-command window

At most `HardwareHealth::kMaxOutstandingAcks` (8) commands per motor may be in flight. The window is
a fixed-capacity ring allocated with the object, so the write path does not allocate; a test counts
allocations across a steady-state run and a full-window burst and asserts zero.

The bound is not arbitrary. The sequence number is one byte, so an unbounded queue would eventually
hold two entries with the same sequence and an incoming ACK could not be attributed to either. The
write path checks the window *before* the frame goes to the bus: a full window, or a sequence that is
already in flight, refuses the send rather than sending a frame whose ACK cannot be matched. A full
window is treated as ACK loss, not as a send failure: `write()` skips that motor and leaves the
outstanding commands to the ACK-timeout check in `read()`, so the fault is reported against the ACK
path with the existing message.

What this does not buy: **zero allocation is not a real-time guarantee.** `send_command()` still
blocks on the SocketCAN write for up to `kSendTimeout`, the receive path waits for the driver, and the
`std::chrono::steady_clock::now()` reads are not free. The window bounds memory and makes ACK
attribution unambiguous; it does not bound the time any of those calls takes.

SocketCAN warning frames are reported in `/diagnostics` and do not stop the stack. BUS-OFF and
TX-timeout frames are fatal: the hardware clears commands, sends its one safe-stop attempt, latches
the fault, and returns an error until the hardware is reactivated.

## Fault injection

Faults are disabled by default. Every-N settings are deterministic, which keeps failures
repeatable during tests.

![Fault injection, timeout checks, watchdog, and safe-stop paths](docs/assets/readme/safety-path.svg)

```bash
ros2 launch vcan_diffbot_demo demo.launch.py \
  drop_command_every_n:=5 \
  drop_feedback_every_n:=7 \
  feedback_delay_ms:=50 \
  malformed_feedback_every_n:=11 \
  error_frame_every_n:=13
```

| Launch argument | Behavior |
| --- | --- |
| `drop_command_every_n` | Drops every Nth command and its ACK |
| `drop_feedback_every_n` | Drops every Nth encoder feedback frame |
| `drop_command_node_id` | Drops every command and ACK for one motor node ID; `0` disables selection |
| `drop_feedback_node_id` | Drops all feedback for one motor node ID; `0` disables selection |
| `feedback_delay_ms` | Queues feedback until the configured delay expires |
| `malformed_feedback_every_n` | Sends every Nth feedback frame with DLC 7 |
| `error_frame_every_n` | Adds a SocketCAN error frame every Nth feedback frame |
| `spawn_controllers` | Set to `false` for hardware-only diagnostics |

For a deterministic one-sided timeout, drop right-motor feedback by node ID:

```bash
ros2 launch vcan_diffbot_demo demo.launch.py \
  drop_feedback_node_id:=2 \
  spawn_controllers:=false
```

Use the every-N arguments above for repeatable intermittent command or feedback loss.

## Tests

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select vcan_diffbot_demo
source install/setup.bash
colcon test --packages-select vcan_diffbot_demo
colcon test-result --verbose
```

The complete CTest suite covers:

- byte-level protocol encoding and validation;
- motor acceleration, encoder integration, and watchdog behavior;
- plugin loading, lifecycle safety, ACK health, and CAN filters;
- raw CAN faults and the complete differential-drive control loop;
- one-sided feedback loss and bounded safe-stop traffic.

It is expected to finish with zero errors, zero failures, and zero skipped tests.

Launch tests create process-specific virtual CAN interfaces instead of sharing `vcan0`. Creating
an interface requires root or passwordless non-interactive `sudo`. Each test deletes only the
interface it created.

## Project layout

```text
src/vcan_diffbot_demo/
|-- config/                  controller and virtual motor parameters
|-- include/                 CAN protocol, filters, health tracking, hardware interface
|-- launch/demo.launch.py    complete demo launch
|-- scripts/setup_vcan.sh    idempotent vcan setup
|-- src/                     hardware plugin and virtual motor node
|-- test/                    unit and SocketCAN launch tests
`-- urdf/                    DiffBot model and ros2_control description
```

## Troubleshooting

### `vcan0` does not exist

Recreate it after restarting WSL:

```bash
bash src/vcan_diffbot_demo/scripts/setup_vcan.sh
```

### Tests cannot create an interface

Run the tests as root or configure passwordless access for the required `ip link` commands. Test
setup uses `sudo -n`, so it exits instead of waiting for a password prompt.

### The hardware reports an ACK or feedback timeout

Check that only one demo stack is using `vcan0`, then inspect the bus:

```bash
candump -L vcan0
```

You should see command, ACK, and feedback frames for both node IDs.

### `vcan` round trips stop working after upgrading `ros2_socketcan`

`ros2_socketcan` 1.4.0 added an `enable_loopback` sender argument that defaults to `false`, and it
now sets `CAN_RAW_LOOPBACK=0` on the sender socket. A `vcan` interface has no physical medium, so
local loopback is the only path that delivers a frame to the other processes bound to the same
interface. With loopback disabled, `virtual_motor_node` and the hardware interface never observe
each other's frames: commands appear to be sent, yet every ACK, feedback, `/diagnostics`, and
`/joint_states` expectation times out.

This repository constructs both senders through `vcan_diffbot_demo::make_loopback_sender`, which
requests loopback explicitly on releases that expose the argument and falls back to the previous
constructor otherwise. Keep using it instead of constructing `SocketCanSender` directly, and see
`docs/PORTABILITY.md` for the supported `ros2_socketcan` range.

## Hardware-in-the-loop procedure (CAN-FD)

`vcan` proves the protocol logic, not the physical bus. Before treating the CAN-FD profile as
validated on real hardware, record the following on the target bench. Nothing in this repository
claims these figures.

| Item | Record |
| --- | --- |
| Controller / adapter | CAN controller and USB/PCIe adapter model, driver and firmware version |
| Arbitration bitrate | configured value, and how it was confirmed |
| Data bitrate | configured value, and how it was confirmed |
| BRS | enabled or disabled, and whether both endpoints agree |
| Sample point | arbitration and data phase sample points |
| Bus load | worst-case load during the command/feedback cycle |
| Latency | command-to-ACK and feedback period, measured on the wire |
| Errors | TEC/REC counters, error frames, and BUS-OFF count over the run |

Procedure:

1. Bring up the interface with the recorded bitrate and BRS settings.
2. Run the demo with `transport:=canfd` and confirm the startup log reports the expected profile.
3. Capture traffic with `candump -L <interface>` and confirm command, ACK, and feedback lengths
   match the FD layouts above.
4. Inject the electrical faults `vcan` cannot model (termination loss, shorted bus, single-node
   disconnect) and record the error counters and the resulting safe-stop behavior.
5. Repeat with `transport:=classic_can` to confirm both profiles still meet the same contract.

## Demo scope

This repository validates the software control contract, SocketCAN transport, state feedback,
watchdogs, and safe-stop behavior. `vcan` does not model physical motor loads, electrical CAN
faults, arbitration timing, encoder noise, or production safety certification. Those require real
hardware, bus instrumentation, calibration, and system-level safety analysis.

## References

- [ros2_control demos, example 2](https://github.com/ros-controls/ros2_control_demos/tree/master/example_2)
- [ros2_control](https://github.com/ros-controls/ros2_control)
- [ros2_controllers](https://github.com/ros-controls/ros2_controllers)
- [ros2_socketcan](https://github.com/autowarefoundation/ros2_socketcan)
