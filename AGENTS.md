<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# AGENTS.md

This file provides guidance to AI coding agents when working with code in this repository.

## Project Overview

BB.Servo.Robotis is a Beam Bots integration library for driving Dynamixel servos via
the Robotis Protocol 2.0 over serial. It provides controller, actuator, and parameter
bridge modules that plug into the BB robotics framework's DSL.

Unlike PWM servos, Dynamixel servos provide closed-loop position feedback, so no
separate sensor module is required.

## Build and Test Commands

```bash
mix check --no-retry    # Run all checks (compile, test, format, credo, dialyzer, reuse)
mix test                # Run tests
mix test path/to/test.exs:42  # Run single test at line
mix format              # Format code
mix credo --strict      # Linting
```

The project uses `ex_check` - always prefer `mix check --no-retry` over running individual tools.

## Architecture

### Component Hierarchy

```
Controller (GenServer)
    |
    v wraps
Robotis (Serial communication)
    ^
    | used by
Actuator (GenServer) --writes goal_position--> ETS table <--reads/clears-- Controller
    |
    v registers with (receives ETS table ref)
Controller --publishes--> JointState (position feedback)
          --publishes--> ServoStatus (status monitoring)

Bridge (GenServer) --reads/writes--> Controller --reads/writes--> Servo registers
```

### Key Modules

- **Controller** (`lib/bb/servo/robotis/controller.ex`) - GenServer wrapping the `Robotis` library.
  Owns a shared ETS table and runs a fixed-rate control loop (default 100Hz) that reads pending
  commands from ETS, writes them to the bus, reads positions via `fast_sync_read`, and publishes
  `JointState` messages. Status polling runs on a counter within the same loop. Implements the
  `BB.Controller` behaviour, including its `disarm/1` safety callback.

  `disarm/1` must work with the controller dead, because `BB.Safety` runs it after crashes and
  topology failures. It asks the live controller first (`:disable_all_torque`, bounded at 2s);
  if that call exits, times out, or the robot's registry has gone (which *raises*
  `ArgumentError`, not exits), it opens the port itself from the registered opts — port, baud
  rate, control table, servo IDs — and does the same writes: a broadcast torque-off, then an
  acknowledged write per servo. `:ok` only if every registered servo acknowledged. The
  controller re-registers with `BB.Safety` each time a servo registers, so `servo_ids` stays
  whole. That relies on bb ≥ 0.37, where a registration replaces the previous one under the
  same path and survives the registering process dying.

  Two serial-port facts this depends on, both measured on a pty pair:

  - `Circuits.UART` takes an exclusive `flock` on the port, so a stuck controller that still
    holds it makes the fallback's open fail (`Disconnected`) rather than collide on the bus.
    The lock goes with an OS process that exits a moment after its BEAM owner, so the fallback
    retries the open for 250ms.
  - `Circuits.UART` doesn't trap exits, so stopping `Robotis` with `:normal` leaves its UART
    process alive and holding the lock. `terminate/2` unlinks and stops it with `:shutdown`.

  `Robotis.start_link/1` links and crashes in `init/1` on a port that won't open, so the
  fallback opens the bus from a spawned, exit-trapping helper the caller only monitors.
  Without real hardware none of this is covered beyond the test doubles and a pty.

  Every write to `torque_enable` goes through the controller, so it caches each servo's torque
  state in the ETS row. That lets an actuator tell whether its goal will be acted on without a
  bus round trip. `{:resume_servo, id, goal}` is the ordered way back under power: the goal is
  written and acknowledged *before* torque comes on, so a servo that has drifted while passive
  doesn't lunge for the goal it was chasing when torque was cut.

- **Actuator** (`lib/bb/servo/robotis/actuator.ex`) - GenServer that receives position commands
  (radians), converts to servo position (0-4095), writes `goal_position` to the controller's
  ETS table, and publishes `BB.Message.Actuator.BeginMotion` messages. Accepts commands sent via
  `BB.Actuator.set_position/4`, which publishes for observers and waits for the driver to accept,
  or via the same function under `delivery: :direct`, which casts for control paths that can't
  afford the round trip. Either way they arrive at `handle_command/2`; `BB.Actuator.Server` checks
  arm state and applies the joint's transmission before the driver sees them.

  `capabilities/1` declares `:position_feedback`, because the controller reads `present_position`
  back off the bus and publishes it as `JointState`. That is what keeps `BB.Robot.State` current
  for a robotis joint, and what stops `BB.Dsl.Verifiers.ValidatePositionFeedback` warning about a
  joint with no sensor in its DSL block. Velocity and effort are not declared: the servos report
  them, but the controller doesn't read them.

  It also handles `Command.Stop` (cut torque, joint goes passive) and `Command.Hold` (re-apply
  torque where the joint is now resting; a no-op if it never went passive). Any command to a
  joint left passive by a `Stop` resumes on the way past, so callers needn't pair the two.

  A bus write that fails while a command is being handled — `Stop`'s torque cut, or a resume
  — is refused with `{:reply, {:error, %BB.Error.Hardware.BusError{}}, state}`, and the
  actuator keeps running. The controller builds the error in its torque-write and
  `:resume_servo` handlers, so its `bus` is the serial port, as in `disarm/1`'s errors;
  `address` is the servo ID, `operation` `:disable_torque` or `:resume_servo` (or
  `:enable_torque` for a torque-on write), and `reason` the reason the bus gave. bb
  hands that to a `:pubsub` caller as its return value and to a `:direct` caller that set
  `reply_on_reject?`; a `:broadcast` one only gets the log. The fast path, a goal for a servo
  already under power, only queues it in ETS, and the controller's tick writes it without
  waiting for a status packet, so a failure there is never seen. A refused command changes
  nothing: a refused `Velocity` or `Effort` arms no expiry, and the expiry of whatever command
  is still driving the servo stays armed. A `duration` expiry has no
  caller to refuse, so a failed write there still stops the actuator with the same `BusError`,
  and `init/1` brings the servo back up from torque off. Covered end to end, under a real
  `BB.Actuator.Server`, by `actuator_refusal_test.exs`.

  It monitors the controller it registered with and stops when that controller goes down.
  The ETS table belongs to the controller, and the mode, scales and profile velocity it sets
  up at startup were written over a bus the replacement reopens from scratch — so recovery
  is `init/1` running again, not a second path that re-registers in place.

  On the way back up it races the controller and loses, so `init/1` waits
  `:controller_grace` (100ms by default) for an unregistered controller before failing.
  That pause is also what gives the joint supervisor's restart budget any meaning:
  `Supervisor` re-runs a failed start with no backoff, so three attempts otherwise take
  about 30µs in total. Measured, not estimated — 20 failed restarts in 219µs.

  `:mode` fixes the servo's operating mode at startup and decides what
  `command_payloads/1` declares — position, velocity, current, or current-based position.
  Anything outside the mode's list is refused by the framework with
  `BB.Error.State.UnsupportedCommand`. The mode is validated against the servo's reported
  `model_number` (see **Model** below) and written once while torque is already off, because
  changing it resets PID gains, profile velocity/acceleration and goal current — so it is never
  changed at runtime.

- **Model** (`lib/bb/servo/robotis/model.ex`) - What each Dynamixel can do, keyed on the
  `model_number` it reports: supported operating modes, and the torque constant (Nm/A) published
  in its specification table, used to turn `Command.Effort` into a current. Neither is readable
  from the bus or derivable from the control table, and one bus can mix models — an XM430 and an
  XL430 answer to the same control table but only one does current control. Unknown models are
  drivable in position mode and refused for anything else.

- **Bridge** (`lib/bb/servo/robotis/bridge.ex`) - Parameter bridge exposing servo control table
  parameters through the BB parameter system. Parameters are identified as `"servo_id:param_name"`.

- **ParamMetadata** (`lib/bb/servo/robotis/bridge/param_metadata.ex`) - Metadata for control table
  parameters. Categorises parameters as info (read-only), config (requires torque off), or control
  (runtime writable).

- **ServoStatus** (`lib/bb/servo/robotis/message/servo_status.ex`) - Message struct for servo status
  information (temperature, voltage, current, hardware errors). The controller publishes each
  servo's status at its joint's `JointState` path, `[:sensor, controller_name, joint_name]`, with
  the joint name as `frame_id`; subscribers tell the two apart by `message_types`. A numeric
  reading that failed is published as `nil`, never as `0.0`, and going to or from `nil` always
  counts as a change.

### BB Framework Integration

The library uses BB's:
- `BB.Controller` behaviour for controller lifecycle
- `BB.Actuator` behaviour for actuator lifecycle
- `BB.Bridge` behaviour for parameter bridge
- `BB.Message` for typed message payloads
- `BB.Safety` API to register the controller and actuators, and report hardware errors
- `BB.publish`/`BB.subscribe` for hierarchical PubSub by path
- `BB.Process.call` to communicate with sibling processes via the robot registry
- ETS for low-latency command passing from actuators to controller
- `Spark.Options` for configuration validation
- Joint limits from robot topology to derive servo parameters

### Command Interface

Send commands using the `BB.Actuator` module:

```elixir
# Arm first — a disarmed robot refuses commands before they reach the driver
{:ok, cmd} = MyRobot.arm()
{:ok, :armed, _} = BB.Command.await(cmd)

# Publishes for observers and waits for the driver. Takes a name or a full path.
:ok = BB.Actuator.set_position(MyRobot, :servo, 0.5)
:ok = BB.Actuator.set_position(MyRobot, [:base, :shoulder, :servo], 0.5)

# Direct delivery (fire-and-forget, lower latency). Always returns `:ok`; pass
# `reply_on_reject?: true` and a `command_id` to be sent
# `{:bb, :command_rejected, :servo, command_id, reason}` on a refusal.
BB.Actuator.set_position(MyRobot, :servo, 0.5, delivery: :direct)

# Go passive — the joint can be backdriven by hand, and will sag under load
BB.Actuator.stop(MyRobot, :servo)

# Back under power, holding wherever it came to rest
BB.Actuator.hold(MyRobot, :servo)

# Only in an actuator configured `mode: :velocity` / `:current`
BB.Actuator.set_velocity(MyRobot, :wheel, 2.0, duration: 500)
BB.Actuator.set_effort(MyRobot, :gripper, 0.4)
```

`stop/3` is not the safety path: it leaves the robot armed and commandable. Making the
hardware safe is `MyRobot.disarm()`, which is robot-wide.

### Integration Pattern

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

  parameters do
    bridge :robotis, {BB.Servo.Robotis.Bridge, controller: :dynamixel}
  end

  topology do
    link :base do
      joint :shoulder do
        type :revolute

        limit lower: ~u(-90 degree), upper: ~u(90 degree),
              velocity: ~u(60 degree_per_second), effort: ~u(1 newton_meter)

        actuator :servo, {BB.Servo.Robotis.Actuator,
          servo_id: 1,
          controller: :dynamixel
        }

        link :upper_arm do
        end
      end
    end
  end
end
```

### Testing

Tests use Mimic to mock `BB`, `BB.Process`, `BB.Robot`, and `Robotis`. Test support modules are
in `test/support/`.

## Dependencies

- `bb` - The Beam Bots robotics framework
- `robotis` - Low-level Robotis/Dynamixel Protocol 2.0 driver

### Message Flow

```
BB.Actuator.set_position()
    |
    v
Actuator receives Command.Position
    |
    v
Actuator writes goal_position to ETS table
    |
    v
Actuator publishes BeginMotion

Controller tick loop (unified, default 100Hz):
    |
    v
1. Read pending commands from ETS → write_raw to servos → clear ETS commands
    |
    v
2. Read present_position via fast_sync_read → update ETS → publish JointState
    |
    v
3. Every N ticks: read temperature/voltage/current/errors → publish ServoStatus
    |
    v
4. Report hardware errors to BB.Safety
```

### Supported Control Tables

- `Robotis.ControlTable.XM430` - XM430 series (W210, W350)
- `Robotis.ControlTable.XL330` - XL330-M288

`Robotis.ControlTable.XL320` is rejected by the controller's `:control_table`
option. The XL320 is an earlier servo generation whose control table has none of
the registers this driver drives, and whose 1024-step travel doesn't match the
12-bit position conversion used throughout.


## Licensing headers

Every source file must carry an SPDX header — a `#`-style comment for code, an
HTML comment for Markdown, or a `<file>.license` sidecar for files that can't
hold comments (binaries, JSON, lockfiles). `mix check` runs `reuse lint` and
fails the build if one is missing.

When you create a new file, its `SPDX-FileCopyrightText` line must credit **the
user you are working for** — not you (the agent), and not this repo's original
author. Take their name from `git config user.name` (add their `user.email` if
you include one) and use the current year. Match the neighbouring files'
`SPDX-License-Identifier` (usually `Apache-2.0`):

```
SPDX-FileCopyrightText: <current year> <your user's name>

SPDX-License-Identifier: Apache-2.0
```

Never copy an existing file's copyright line onto a new file — that credits the
wrong person. When you only edit an existing file, leave its headers unchanged.
