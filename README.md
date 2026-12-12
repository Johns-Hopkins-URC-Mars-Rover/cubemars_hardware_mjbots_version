# cubemars_hardware

This package contains a [ros2_control](https://control.ros.org/master/index.html) hardware interface to control the CubeMars AK series motors with a `SystemInterface`. It was tested on two AK70-10.

## Motor Setup
The package assumes that the motor is setup in servo mode.

To adjust the motor settings you connect the motor with the R-link and use the "Upper Computer" program. More information is available on the CubeMars [Technical Support and Download page](https://www.cubemars.com/article.php?id=261).

Make sure that you enable "Send status over CAN" (called `send_can_status` in AppParams). Otherwise the state interfaces will not work properly. Also, the upload frequency of the actuators should be at least as fast as the update rate of the controller manager. If no CAN message is received during one update loop you will get a warning in the `read` function.

Example motor settings can be found in [our main repo](https://github.com/OpenFieldAutomation-OFA/ros-weed-control/tree/main/.motor_params/cubemars).

## mjbots pi3hat
The package uses the mjbots pi3hat C++ library instead of SocketCAN. The
vendored pi3hat submodule is the Johns Hopkins fork, whose flashed firmware
uses extended CAN frames for all CAN identifiers. Configure the CubeMars
motors for servo mode, 1 Mbit/s CAN, and enabled CAN status responses.

The `can_channel` parameter selects the pi3hat connector:

| Connector | Channel |
|-----------|---------|
| JC1       | 1       |
| JC2       | 2       |
| JC3       | 3       |
| JC4       | 4       |
| JC5       | 5       |

The pi3hat driver accesses Raspberry Pi hardware directly and normally
requires root privileges. Build and run the hardware interface on the
Raspberry Pi.

## Hardware Interface
The following command interfaces are published:
- `position`: Position(-Speed) Loop Mode
- `velocity`: Speed Loop Mode
- `effort`: Current Loop Mode

Your `ros2_control` controller can only claim one of the command interfaces. Claiming multiple command interfaces at the same time is not possible.

The following state interfaces are published:
- `position`
- `velocity`
- `effort`
- `temperature`

The hardware interfaces can also be listed by starting the controller manager and running the following command.
```
ros2 control list_hardware_interfaces
```

## `ros2_control` Parameters
An example `ros2_control` URDF config with this hardware interface can be found in [our main repo](https://github.com/OpenFieldAutomation-OFA/ros-weed-control/blob/main/ofa_moveit_config/ros2_control/ofa_robot.ros2_control.xacro).

`hardware` tag:
- `can_channel`: pi3hat CAN channel, 1 through 5
- `can_log_file`: OPTIONAL. Path to an append-only CSV file for received CAN frames. Omit or leave empty to disable logging. The file includes raw frame IDs/bytes and decoded status fields, current, and estimated torque; a header is written when the file is empty. Use an absolute path for predictable launch behavior. If the file cannot be opened, hardware initialization fails. A runtime write failure is reported and disables logging without stopping hardware reads.
- `torque_trip_duration_ms`: OPTIONAL. Time estimated torque may remain above the continuous trip threshold before a trip. Defaults to 5000 ms.
- `peak_torque_trip_duration_ms`: OPTIONAL. Time estimated torque may remain above `peak_torque` before a trip. Defaults to 40 ms.

`joint` tag:
- `can_id`: CAN ID of the actuator
- `pole_pairs`: Pole pairs. Used for unit conversion
- `gear_ratio`: Gear ratio. Used for unit conversion
- `kt`: Motor torque constant. Used with `gear_ratio` to estimate output torque from current.
- `max_current`: OPTIONAL. Maximum commanded motor current in amperes. Defaults to 18 A.
- `max_torque`: OPTIONAL. Continuous joint torque command limit in Nm. Defaults to 18 Nm. It clamps effort-loop commands and contributes to the measured-effort trip threshold.
- `peak_torque`: OPTIONAL. Peak estimated joint torque trip threshold in Nm. Defaults to the continuous trip threshold, `max(max_torque, kt * gear_ratio * max_current)`. It cannot be lower than that threshold. Exceeding it for `peak_torque_trip_duration_ms` sends a zero-current command for that joint and returns a hardware error. Exceeding the continuous trip threshold for `torque_trip_duration_ms` has the same response. Neither threshold limits torque in speed or position mode before a trip.
- `max_velocity`: OPTIONAL. Maximum commanded joint velocity in rad/s. Defaults to 300 rpm (approximately 31.4 rad/s). Position-only mode cannot enforce this limit; use both `vel_limit` and `acc_limit` to select position-speed mode.
- `enc_off`: OPTIONAL. Encoder offset in $\text{rad}$. (see explanation below)
- `vel_limit`: OPTIONAL. Velocity limit in $\text{rad}/\text{s}$. (see explanation below)
- `acc_limit`: OPTIONAL. Acceleration limit in $\text{rad}/\text{s}^2$. (see explanation below)
- `read_only`: OPTIONAL. If set to 1, the current position is logged and no commands are sent to the motors.

The reported effort is an estimate based on the status-current field, `kt`, and `gear_ratio`; it assumes no gearbox losses and has not been calibrated against output torque. The status-current scaling in this driver assumes the v1.0.18 manual's signed int16 value in 0.01 A units; verify that this matches the firmware 2.0 status frame before relying on the estimate for safety trips. The AK70-10 KV100 product data does not specify a permissible peak-torque duration, so the trip durations above are application settings, not manufacturer-approved thermal limits.

To enable CSV logging, add this under the `ros2_control` `<hardware>` element:
```xml
<param name="can_log_file">/tmp/cubemars_can.csv</param>
```
The driver appends one row for every dequeued CAN frame and flushes once per `read()` cycle. `timestamp_utc` is the host time when the frame is processed, and `frame_index` resets each time the driver initializes. `decode_status` distinguishes accepted status frames from motor faults, implausible current, unknown motors, and frames that are not servo status frames. Logging performs synchronous file I/O in the control read path and may affect timing; enable it for diagnostics rather than relying on hard real-time behavior while logging.

### Encoder Offset
For single-encoder motors there might be an offset between your desired origin and the zero position of the motor on startup. You can compensate for this offset by using `enc_off`. Note that for this to work properly, the motor has to be close to the origin on startup, otherwise the encoder value will wrap around.

Models with an output encoder can remember a permanent zero position. It can be set using the following command (replace `XX` with the hexadecimal representation of the CAN ID).
```
cansend can0 000005XX#01
```

### Velocity and Acceleration Limits
The `position` command interface will by default use the Position Mode (servo mode 4) where the motor runs to the specified position at maximum speed and acceleration. If you want to use the Position-Speed Loop Mode (servo mode 6) you have to specify BOTH `vel_limit` and `acc_limit`. This will limit the maximum acceleration and velocity of the motor (trajectory planning). This does not work well together with a `joint_trajectory_controller`.

Note that these limits have no effect if only one is set or if you don't use the `position` command interface.
