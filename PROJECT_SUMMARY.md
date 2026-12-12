# Servo Controller Project Summary

## Overview

This project is a Raspberry Pi Pico 2 firmware controller for a dual-motor servo-style drive system. The firmware uses UART command handling as the host interface and a motor state manager to drive PWM-controlled motor outputs through a simple L293D-style driver arrangement. The current firmware reports **DSP 8.0**.

## Current state

### UART communication layer

The project includes a UART command manager that decodes incoming commands from the host.

All requests and replies are 50 bytes. Each starts with a little-endian 16-bit opcode followed by a 48-byte packed payload union. Compile-time assertions check the union sizes, payload offsets, and frame sizes.

| Request opcode | Command | Purpose |
| ---: | --- | --- |
| 0 | `kGetVer` | Read the DSP version |
| 1 | `kGetTime` | Read the logical DSP time |
| 257 | `kSetTime` | Set the logical DSP time |
| 258 | `kEcho` | Echo host text |
| 259 | `kStartMotor` | Apply motor ID, direction, and PWM level |
| 260 | `kStopMotor` | Stop the selected motor |
| 261 | `kGetMotorSensor` | Read an event-log page |
| 262 | `kGetMotorSensorConversion` | Read output-angle conversion and sensor duty cycle |
| 263 | `kPulseMotor` | Apply PWM for a duration in microseconds, stop, then acknowledge |
| 264 | `kCalibrateMotor` | Move motor 0 to measure and return CW and CCW degrees per 10 ms pulse at PWM 1000 |
| 265 | `kGetMotorCalibration` | Read both stored factors. Both are NaN until the first successful run after boot. |
| 266 | `kGetMotorPosition` | Read motor 0's signed output angle in degrees at the last qualified GP22 crossing. NaN means the reference is unknown. |

For opcode 261, page 0 captures a fresh snapshot. Reply opcode 2 carries up to five 9-byte events, with event code 0 marking the end. A full 400-event capture fills pages 0 through 79 and ends with an empty page 80.

For opcode 262, reply opcode 3 carries the exact rising-to-rising angle ratio in multiples of pi and the measured GP22 high duty cycle in parts per trillion. DSP 5.0 added the duty-cycle field. The angle ratio comes from seven high pulses per wheel A revolution and `(28/16) * (28/14)` wheel A revolutions per wheel B revolution. Each rising-edge tick represents **4*pi/49 radians** of output travel, about **0.25646 rad**. The measured high duty cycle is **42.3080514580%**. It can estimate rising-to-falling travel if the measured time fraction represents the angular fraction. The sensor does not determine rotation direction on its own.

See [SERVO_INTEGRATE.md](SERVO_INTEGRATE.md) for exact byte layouts, Python decoding, and live test notes. Bump the DSP major version for every UART API change.

The command manager processes incoming data and sends acknowledgements, text responses, and compact binary sensor replies as needed.

### Time handling

The firmware supports time state tracking with a reference clock and elapsed time calculations based on microseconds. This allows the Pico to maintain a logical DSP time and answer `GetTime` requests from the host.

### Motor management

The project now includes a motor manager state machine with the following behavior:

- `start_motor(motor, direction, speed)`
- `stop_motor(motor)`
- `pulse_motor(motor, direction, pwm, duration_us)`
- state transitions between idle and in-motion
- direction and speed updates while a motor is already active
- GPIO and PWM output handling for each motor

The motor manager owns the hardware state, while the communication layer triggers external commands to it.

Both PWM slices use a wrap value of 1000 and a clock divider of 32. At the default 150 MHz system clock, the PWM frequency is about 4.68 kHz and the duty cycle is the applied level divided by 1001. Commands use raw PWM levels from 0 to 1000. The firmware clamps higher values to 1000 and disables the output at zero.

DSP 5.2 keeps motor 0 enabled during each nonzero PWM command and pulses the selected direction input. During PWM-low the bridge drives both motor terminals low. Motor 1 uses PWM on enable. The startup and sustain sweep in [HANDOVER_MOTOR_SENSOR_PROTOCOL.md](HANDOVER_MOTOR_SENSOR_PROTOCOL.md) used DSP 5.1 with PWM on enable for motor 0.

### GP22 sensor edge capture

The firmware also includes a GP22 input capture module for edge timing on the sensor line. This is currently the only implemented sensor input and is associated with motor index `0`.

- Sensor GPIO: GP22
- Motor mapping for now: motor `0` -> GP22 sensor
- Motor index `1` is not yet mapped to a sensor input
- Motor index `2` is not defined / TBD and is intentionally not supported in the current protocol

- PIO samples GP22 at about 5 MHz and DMA buffers the samples. The firmware decodes rising and falling transitions and derives their timestamps from sample position, anchored to the Pico's monotonic timer.
- The 400-entry event ring records GP22 rising and falling edges for motor 0 and applied settings for either motor. A motor setting record includes motor ID, direction, and PWM level. Its timestamp is taken before the hardware update, which runs with interrupts masked.
- A separate snapshot provides stable, oldest-first UART paging while capture continues. Event timestamps on the wire are the low 32 bits of monotonic microseconds. Compute elapsed intervals with unsigned wrap handling. The logical clock set by `kSetTime` is independent of these timestamps.
- The Python host can keep a raw view of GP22 and qualify edge bursts for motion analysis. The handoff specifies a 25 us quiet window and timestamps a confirmed transition at the first crossing in the burst.

The capture path is implemented in `motor_controller.c` and `motor_sensor.pio`. `log_manager.c` holds the live ring and paging snapshot.

A successful calibration sets the final parking boundary to 0°. The position estimator counts qualified GP22 intervals with CW positive and CCW negative, including coast-down. After a settled reversal, the first crossing revisits the previous boundary. A capture gap or an ambiguous reversal invalidates the position reference.

## GPIO assignment

UART pins remain reserved for communication:

- UART TX: GP4
- UART RX: GP5

Sensor input pins:

- GP22: sensor edge capture input for motor index `0` (currently implemented)
- Motor index `1` sensor input: not yet assigned
- Motor index `2`: TBD / not yet defined

Motor pins are configured as:

- Motor 1 enable: GP16
- Motor 1 IN1 / forward PWM: GP17
- Motor 1 IN2 / reverse PWM: GP18
- Motor 2 PWM: GP19
- Motor 2 IN3: GP20
- Motor 2 IN4: GP21

Motor 1 and Motor 2 are hardware labels for UART motor IDs 0 and 1, respectively.

These are set up for a basic L293D-style motor driver with one PWM enable per motor and two direction pins per motor.

## Build status

The firmware builds successfully with the Pico SDK and produces output artifacts in the `build/` directory, including:

- `servo_controller.elf`
- `servo_controller.bin`
- `servo_controller.uf2`

## Next work areas

The immediate priority is to characterize startup and sustain thresholds and measure steady-state speed versus PWM for closed-loop control. Continue validating the edge filter across the speed range and both directions. See [HANDOVER_MOTOR_SENSOR_PROTOCOL.md](HANDOVER_MOTOR_SENSOR_PROTOCOL.md).

Planned extensions for the next stage include:

1. adding higher-level motor control APIs, such as brake, ramp, or acceleration helpers
2. refining the motor state machine with more explicit command states and transitions
3. adding validation and safety checks for invalid motor IDs, direction values, and speed ranges
4. preparing a more advanced host-side control layer for high-level motion commands
5. continuing hardware validation with the PC host and live FTDI captures

## Files in the project

- `servo_controller.c` - main firmware entry point
- `comm_manager.h` - UART protocol definitions
- `comm_manager.c` - UART receive/state processing logic
- `motor_manager.h` - public motor API
- `motor_manager.c` - state-machine-driven motor control implementation
- `motor_controller.h` - GP22 capture API and mechanical conversion constants
- `motor_controller.c` - GP22 PIO/DMA capture and timestamp reconstruction
- `motor_sensor.pio` - GP22 sampling program
- `log_manager.c` and `log_manager.h` - motor event ring and UART paging snapshot
- `Version.h` - UART-reported firmware version
- `CMakeLists.txt` - Pico SDK build configuration
- `HANDOVER_MOTOR_SENSOR_PROTOCOL.md` - calibration handover and latest motor sweep
- `SERVO_INTEGRATE.md` - shared DSP and Python protocol, findings, and test coordination
- `.github/copilot-instructions.md` - host-side UART generation guidance
