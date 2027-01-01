<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

<img src="https://github.com/beam-bots/bb/blob/main/logos/beam_bots_logo.png?raw=true" alt="Beam Bots Logo" width="250" />

# Beam Bots Robotis/Dynamixel servo control

[![CI](https://github.com/beam-bots/bb_servo_robotis/actions/workflows/ci.yml/badge.svg)](https://github.com/beam-bots/bb_servo_robotis/actions/workflows/ci.yml)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache--2.0-green.svg)](https://opensource.org/licenses/Apache-2.0)
[![Hex version badge](https://img.shields.io/hexpm/v/bb_servo_robotis.svg)](https://hex.pm/packages/bb_servo_robotis)
[![Hexdocs badge](https://img.shields.io/badge/docs-hexdocs-purple)](https://hexdocs.pm/bb_servo_robotis)
[![REUSE status](https://api.reuse.software/badge/github.com/beam-bots/bb_servo_robotis)](https://api.reuse.software/info/github.com/beam-bots/bb_servo_robotis)
[![Ask DeepWiki](https://deepwiki.com/badge.svg)](https://deepwiki.com/beam-bots/bb_servo_robotis)

# BB.Servo.Robotis

BB integration for driving Dynamixel servos via the Robotis Protocol 2.0 over serial.

This library provides controller, actuator, and parameter bridge modules for
integrating Dynamixel servos with the Beam Bots robotics framework. Unlike
PWM servos, Dynamixel servos provide closed-loop position feedback.

## Features

- **Closed-loop position feedback** - Servos report their actual position
- **Multiple servos on one bus** - All servos share a single serial connection
- **Safety integration** - Torque is automatically disabled when the robot is disarmed or crashes
- **Status monitoring** - Temperature, voltage, current, and hardware error reporting
- **Parameter access** - Read and write servo configuration via the BB parameter system

## Supported Servos

Currently supports the following servo families via the U2D2 USB adapter:

- XM430 (W210, W350)
- XL330-M288

## Installation

Add `bb_servo_robotis` to your list of dependencies in `mix.exs`:

```elixir
def deps do
  [
    {:bb_servo_robotis, "~> 0.7.0"}
  ]
end
```

## Requirements

- U2D2 USB adapter or compatible serial interface
- Dynamixel servos using Protocol 2.0
- BB framework (`~> 0.39`)

## Usage

Define a controller and joints with servo actuators in your robot DSL:

```elixir
defmodule MyRobot do
  use BB

  controllers do
    controller :dynamixel, {BB.Servo.Robotis.Controller,
      port: "/dev/ttyUSB0",
      baud_rate: 1_000_000,
      control_table: Robotis.ControlTable.XM430
    }
  end

  topology do
    link :base do
      joint :shoulder do
        type :revolute

        limit lower: ~u(-90 degree), upper: ~u(90 degree),
              velocity: ~u(60 degree_per_second), effort: ~u(1 newton_meter)

        actuator :shoulder_servo, {BB.Servo.Robotis.Actuator,
          servo_id: 1,
          controller: :dynamixel
        }

        link :upper_arm do
          joint :elbow do
            type :revolute

            limit lower: ~u(-90 degree), upper: ~u(90 degree),
                  velocity: ~u(60 degree_per_second), effort: ~u(1 newton_meter)

            actuator :elbow_servo, {BB.Servo.Robotis.Actuator,
              servo_id: 2,
              controller: :dynamixel
            }

            link :forearm do
            end
          end
        end
      end
    end
  end
end
```

The actuator automatically derives its configuration from the joint limits - no
need to specify servo rotation range or speed separately. Position feedback is
handled by the controller, and the actuator declares `:position_feedback` in
`capabilities/1`, so no separate sensor is needed.

## Sending Commands

Use the `BB.Actuator` module to send commands to servos. Arm the robot first —
commands to a disarmed robot are refused before they reach the driver:

```elixir
{:ok, cmd} = MyRobot.arm()
{:ok, :armed, _} = BB.Command.await(cmd)
```

Delivery differs in transport, not in what the driver sees: a command arrives
at the actuator's `handle_command/2` either way, and neither route can skip the
framework's arm check or its joint-to-motor transmission.

Every function takes either the actuator's unique name or its full path
through the topology.

### Default Delivery (published, and waited on)

The command is published for observers — logging, replay, other subscribers —
and delivered to the driver by a call, so the return value says whether the
joint is moving:

```elixir
# By name
:ok = BB.Actuator.set_position(MyRobot, :shoulder_servo, 0.5)

# Or by full path
:ok = BB.Actuator.set_position(MyRobot, [:base, :shoulder, :shoulder_servo], 0.5)

# With options
case BB.Actuator.set_position(MyRobot, :shoulder_servo, 0.5,
       command_id: make_ref(),
       timeout: 1000
     ) do
  :ok -> :ok
  {:error, reason} -> handle_error(reason)
end
```

### Direct Delivery (for time-critical control)

The command is cast instead of called, for control paths that can't afford the
round trip. It always returns `:ok` — don't write an error branch that can never
run. To hear about a refusal, including a bus write the driver couldn't make,
pass `reply_on_reject?: true` and a `command_id`, and the refusal arrives as a
message. It comes later, once the actuator has handled the cast, so handle it in
the calling process's own message loop rather than waiting for it in line:

```elixir
BB.Actuator.set_position(MyRobot, :shoulder_servo, 0.5, delivery: :direct)

# In a GenServer driving the joint:
def handle_info(:tick, state) do
  :ok =
    BB.Actuator.set_position(MyRobot, :shoulder_servo, next_position(state),
      delivery: :direct,
      command_id: make_ref(),
      reply_on_reject?: true
    )

  {:noreply, state}
end

def handle_info({:bb, :command_rejected, :shoulder_servo, _command_id, reason}, state) do
  {:noreply, handle_error(reason, state)}
end
```

## Components

### Controller

`BB.Servo.Robotis.Controller` manages the serial connection to the Dynamixel
bus. Define one controller per U2D2 adapter. The controller handles:

- Serial communication with servos
- Position feedback polling for all registered servos
- Status monitoring (temperature, voltage, current, errors)
- Torque enable/disable on arm/disarm

**Options:**

| Option | Type | Default | Description |
|--------|------|---------|-------------|
| `port` | string | required | Serial port path (e.g., "/dev/ttyUSB0") |
| `baud_rate` | integer | 1_000_000 | Baud rate in bps |
| `control_table` | module | `Robotis.ControlTable.XM430` | Servo control table (any `Robotis.ControlTable` implementation bar `Robotis.ControlTable.XL320`, which this driver can't drive) |
| `loop_interval_ms` | integer | 10 | Control loop interval (100 Hz default) |
| `status_poll_interval_ms` | integer | 1000 | Status polling interval (0 to disable) |
| `disarm_action` | atom | `:disable_torque` | Action on disarm (`:disable_torque` or `:hold`) |

### Actuator

`BB.Servo.Robotis.Actuator` controls a single servo on the bus.

**Options:**

| Option | Type | Default | Description |
|--------|------|---------|-------------|
| `servo_id` | 1-253 | required | Dynamixel servo ID |
| `controller` | atom | required | Name of the controller in robot registry |
| `position_deadband` | integer | 2 | Minimum position change (raw units) to publish feedback |

To reverse the servo direction, configure the actuator's transmission with
`reversed?`:

```elixir
actuator :servo, {BB.Servo.Robotis.Actuator, servo_id: 1, controller: :dynamixel} do
  transmission do
    reversed? true
  end
end
```

**Behaviour:**

- Maps joint position limits to servo position (0-360 degrees)
- Clamps commanded positions to joint limits
- Registers with controller for position feedback
- Publishes `BB.Message.Actuator.BeginMotion` after each command
- Torque management is delegated to the controller
- Refuses a command whose bus write fails — a `Stop`'s torque cut, or the
  resume of a joint left passive — with a `BB.Error.Hardware.BusError` carrying
  the reason the bus gave, and keeps running. A goal for a servo already under
  power is written on the controller's next tick without waiting for an answer,
  so a failure there isn't reported
- Stops, and is restarted by its supervisor, when a write fails as a
  command's `duration` runs out, since there is no caller left to refuse

### Position Feedback

Unlike PWM servos, Dynamixel servos report their actual position. The controller
polls all registered servos and publishes `BB.Message.Sensor.JointState` messages.
No separate sensor is needed in the robot definition.

Subscribe to position updates:

```elixir
BB.subscribe(MyRobot, [:sensor, :dynamixel, :shoulder],
  message_types: [BB.Message.Sensor.JointState]
)
```

### Status Monitoring

The controller periodically reads status registers and publishes
`BB.Servo.Robotis.Message.ServoStatus` messages containing:

- `temperature` - Internal temperature in kelvin
- `voltage` - Input voltage in Volts
- `current` - Current draw in Amps
- `hardware_error` - Hardware error flags, 0 when there are none

A reading the controller failed to get is `nil`, never a stand-in such as `0.0`,
so treat `nil` as unknown. A reading that starts failing, or recovers, is
published straight away.

Hardware errors are also reported to the safety system.

Each servo's status is published at the same path as its joint's position
updates, with the joint name as its `frame_id`, so filter on `message_types` to
pick one or the other. Subscribe to one servo's status, or to every servo's on
the controller's bus:

```elixir
alias BB.Servo.Robotis.Message.ServoStatus

BB.subscribe(MyRobot, [:sensor, :dynamixel, :shoulder], message_types: [ServoStatus])
BB.subscribe(MyRobot, [:sensor, :dynamixel], message_types: [ServoStatus])
```

### Parameter Bridge

`BB.Servo.Robotis.Bridge` exposes servo configuration through the BB parameter
system. Parameters are identified by strings in the format `"servo_id:param_name"`.

```elixir
defmodule MyRobot do
  use BB

  parameters do
    bridge :robotis, {BB.Servo.Robotis.Bridge, controller: :dynamixel}
  end
end

# Read parameter
{:ok, 800} = BB.Parameter.get_remote(MyRobot, :robotis, "1:position_p_gain")

# Write parameter (control params)
:ok = BB.Parameter.set_remote(MyRobot, :robotis, "1:position_p_gain", 1000)

# List all parameters
{:ok, params} = BB.Parameter.list_remote(MyRobot, :robotis)
```

Parameter categories:

- **info** - Read-only identification (model_number, firmware_version)
- **config** - EEPROM settings, require torque off to write (limits, operating_mode)
- **control** - RAM settings, writable at runtime (PID gains, profiles)

## How It Works

### Architecture

```
Controller (GenServer)
    |
    v wraps
Robotis (Serial communication)
    ^
    | used by
Actuator (GenServer) --publishes--> BeginMotion
    |
    v registers with
Controller --publishes--> JointState (position feedback)
          --publishes--> ServoStatus (status monitoring)
```

Multiple actuators share a single controller. Each actuator controls a servo
with a unique ID (1-253) on the bus.

### Position Mapping

The actuator maps the joint's position limits to the servo's position range:

```
Joint centre       ->  180 degrees (servo centre)
Joint lower limit  ->  180 - (range/2) degrees
Joint upper limit  ->  180 + (range/2) degrees
```

For a joint with limits `-90 degrees` to `+90 degrees`:
- `-90 degrees` maps to 90 degrees on the servo
- `0 degrees` maps to 180 degrees on the servo
- `+90 degrees` maps to 270 degrees on the servo

### Safety

The controller implements the `BB.Controller` behaviour's `disarm/1` safety
callback, and is the bus's only safety registration — the actuators share its
serial port and leave disarming to it:

- **On arm** - Torque is enabled on all registered servos
- **On disarm** - Torque is disabled (or held, if `disarm_action: :hold`)
- **After a crash** - Torque is disabled even though the controller is gone:
  `disarm/1` opens the serial port itself from the options it registered with
  `BB.Safety`

Disabling torque is a broadcast write, which reaches every servo on the bus,
then an acknowledged write to each registered servo. `disarm/1` reports success
only once every registered servo has acknowledged; otherwise the robot goes to
`:error`, as it does when the port won't open or no servos have registered yet.
A controller that is stuck rather than dead still holds the port, and
`Circuits.UART`'s lock keeps the second connection out, so that is an error too
rather than two writers on one bus. See `BB.Servo.Robotis.Controller` for the
details and timeouts.

Hardware errors detected during status polling are reported to the safety
system and may trigger disarm depending on your safety configuration.

### Motion Lifecycle

When a position command is processed:

1. Actuator clamps position to joint limits
2. Converts angle to servo position (0-4095 units)
3. Sends goal_position to controller
4. Controller writes to servo via Robotis library
5. Publishes `BB.Message.Actuator.BeginMotion` with:
   - `initial_position` - where the servo was
   - `target_position` - where it's going
   - `expected_arrival` - when it should arrive (based on velocity limit)
   - `command_id` - correlation ID (if provided)
   - `command_type` - `:position`

Position feedback is handled separately by the controller's polling loop.

## Documentation

Full documentation is available at [HexDocs](https://hexdocs.pm/bb_servo_robotis).
