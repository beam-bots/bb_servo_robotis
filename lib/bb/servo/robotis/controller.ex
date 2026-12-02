# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.Robotis.Controller do
  @moduledoc """
  A controller that manages a Robotis/Dynamixel servo bus.

  This controller wraps the `Robotis` GenServer and provides a shared ETS table
  for actuators to write commands to. The controller runs a fixed-rate control
  loop that batches all pending commands into writes and reads positions via
  bulk reads (`fast_sync_read`).

  On each loop tick, the controller:

  1. Reads all pending commands from the ETS table
  2. Writes them to the serial bus
  3. Clears the command fields
  4. Reads all servo positions via `fast_sync_read`
  5. Updates the ETS table with current positions
  6. Publishes `JointState` messages for positions that exceed deadband

  ## Configuration

  The controller is typically defined in the robot DSL:

      controllers do
        controller :dynamixel, {BB.Servo.Robotis.Controller,
          port: "/dev/ttyUSB0",
          baud_rate: 1_000_000,
          control_table: Robotis.ControlTable.XM430,
          loop_interval_ms: 10
        }
      end

  ## Options

  - `:port` - (required) The serial port path, e.g., `"/dev/ttyUSB0"`
  - `:baud_rate` - Baud rate in bps (default: 1_000_000)
  - `:control_table` - The servo control table to use (default: `Robotis.ControlTable.XM430`).
    `Robotis.ControlTable.XL320` is rejected: the XL320 is an earlier servo generation
    whose control table has none of the registers this driver drives, and whose 1024-step
    travel doesn't match the 12-bit position conversion used throughout.
  - `:loop_interval_ms` - Control loop interval in ms (default: 10, i.e. 100Hz)
  - `:status_poll_interval_ms` - Status polling interval in ms (default: 1000, set to 0 to disable)
  - `:disarm_action` - Action to take when robot is disarmed (default: `:disable_torque`)
    - `:disable_torque` - Disable torque on all servos (safe default)
    - `:hold` - Keep torque enabled (servos hold position)

  ## ETS Table Structure

  Each registered servo has a row in the ETS table:

      {servo_id, actuator_path, position_deadband, last_position_raw, present_position,
       present_temperature, present_voltage, present_current, hardware_error,
       pending_write, torque_enabled}

  Actuators write `pending_write` — a `{param, raw_value}` pair, naming whichever
  goal register their operating mode acts on — via `:ets.update_element/3`. The
  controller writes and clears them each tick.

  ## Torque state

  `torque_enabled` caches what this controller last told each servo, so an
  actuator can tell whether its goal will actually be acted on without spending a
  bus round trip per command. Every write to `torque_enable` passes through this
  controller — the actuators, the parameter bridge and arming all go through
  `handle_call/3` or `enable_all_torque/1` — which is what makes the cache
  trustworthy.

  It is only meaningful while the robot is armed. Disarming turns torque off
  without updating the cache, because commands can't reach an actuator in that
  state anyway, and arming re-establishes it for every registered servo.

  ## Safety

  This controller is what makes the bus safe: it implements the `BB.Controller`
  behaviour's `disarm/1` callback. The actuators, which share its serial port,
  register a `disarm/1` that does nothing, because `bb` won't arm a robot with
  an unregistered one. With the default `:disable_torque`
  action, `disarm/1` turns torque off in two steps — a broadcast write, which
  reaches every servo on the bus, registered or not, but which no servo answers;
  then an acknowledged write to each registered servo. It reports `:ok` only once
  every one of those has been acknowledged. A servo that doesn't answer doesn't
  stop the others being asked.

  It works whether or not this process is alive, which matters because
  `BB.Safety` runs it after crashes and topology failures too:

  - If the controller answers, it does the writes over the connection it already
    holds. Its answer is final, success or failure: a controller that can answer
    holds the port, so there is no second route to try.
  - If it doesn't answer within two seconds — it has died, the robot's registry
    has gone with it, or it is stuck — `disarm/1` opens the port itself from the
    registered options, does the same writes, and closes it. A controller that
    has only just died may not have let go of the port yet, so opening it is
    retried for a quarter of a second.

  Everything that second route needs is registered with `BB.Safety`: the port,
  baud rate and control table, and the servo IDs. The controller registers again
  each time an actuator registers a servo, so the list is never a prefix of the
  real one. A freshly restarted controller registers an empty list until its
  actuators come back.

  Any of these is `{:error, reason}`, and leaves the robot in `:error`:

  - a servo that didn't acknowledge — `BB.Error.Safety.DisarmFailed` listing a
    `BB.Error.Hardware.BusError` for each;
  - no servos registered — `DisarmFailed` with `reason: :no_servos_registered`,
    after the broadcast has gone out anyway: it means "I don't know what I'm
    responsible for";
  - a port that wouldn't open — `BB.Error.Hardware.Disconnected`. A stuck
    controller still holding it ends up here, because `Circuits.UART` locks the
    port, so the two can never write over each other;
  - no result within two and a half seconds — `BB.Error.Hardware.Timeout`.

  Both waits together fit inside `BB.Safety`'s default of five seconds per
  callback. Give `BB.Safety.disarm/2` a shorter `:timeout` and the second route
  may be cut off.
  """
  use BB.Controller,
    options_schema: [
      port: [
        type: :string,
        doc: "The serial port path (e.g., \"/dev/ttyUSB0\")",
        required: true
      ],
      baud_rate: [
        type: :pos_integer,
        doc: "Baud rate in bps",
        default: 1_000_000
      ],
      control_table: [
        type: {:custom, __MODULE__, :validate_control_table, []},
        type_doc: "`t:module/0`",
        doc: "The servo control table to use",
        default: Robotis.ControlTable.XM430
      ],
      loop_interval_ms: [
        type: :pos_integer,
        doc: "Control loop interval in milliseconds (default: 10, i.e. 100Hz)",
        default: 10
      ],
      status_poll_interval_ms: [
        type: :non_neg_integer,
        doc: "Status polling interval in milliseconds (0 to disable)",
        default: 1000
      ],
      disarm_action: [
        type: {:in, [:disable_torque, :hold]},
        doc: "Action to take when robot is disarmed",
        default: :disable_torque
      ]
    ]

  require Logger

  alias BB.Diagnostic
  alias BB.Error.Hardware.BusError
  alias BB.Error.Hardware.Disconnected
  alias BB.Error.Hardware.Timeout
  alias BB.Error.Protocol.Robotis.HardwareAlert
  alias BB.Error.Safety.DisarmFailed
  alias BB.Message
  alias BB.Message.Sensor.JointState
  alias BB.Servo.Robotis.Message.ServoStatus
  alias BB.StateMachine.Transition

  @position_resolution 4096

  # ETS tuple field indices (positions 2-3 are config, matched via pattern)
  @idx_last_position_raw 4
  @idx_present_position 5
  @idx_present_temperature 6
  @idx_present_voltage 7
  @idx_present_current 8
  @idx_hardware_error 9
  @idx_pending_write 10
  @idx_torque_enabled 11

  # Diagnostic thresholds
  @temp_warning_threshold 55.0
  @temp_error_threshold 70.0
  @voltage_low_threshold 10.0
  @voltage_high_threshold 14.0

  @broadcast_id 0xFE

  # Together these stay inside `BB.Safety`'s default five seconds per disarm
  # callback, so a controller that doesn't answer still leaves time to reach the
  # servos over a connection of `disarm/1`'s own.
  @controller_disarm_timeout_ms 2_000
  @own_connection_timeout_ms 2_500
  @open_retry_window_ms 250
  @open_retry_interval_ms 10

  @doc false
  @spec validate_control_table(term()) :: {:ok, module()} | {:error, String.t()}
  def validate_control_table(Robotis.ControlTable.XL320) do
    {:error,
     "the XL320 is not supported. It is an earlier servo generation, and its control " <>
       "table has none of the registers this driver writes and reads — operating_mode, " <>
       "profile_velocity, goal_velocity, goal_current, present_current and " <>
       "present_input_voltage — nor does its 1024-step travel match the 12-bit position " <>
       "conversion. Use Robotis.ControlTable.XM430 or Robotis.ControlTable.XL330"}
  end

  # Spark.Options' own `{:behaviour, _}` type only checks the value is an atom, so the
  # conformance check is done here. It is safe at this point because component options are
  # validated when the server starts, by which time the control table module is loadable.
  def validate_control_table(control_table) do
    if is_atom(control_table) and Code.ensure_loaded?(control_table) and
         Spark.implements_behaviour?(control_table, Robotis.ControlTable) do
      {:ok, control_table}
    else
      {:error,
       "expected a module implementing the Robotis.ControlTable behaviour, got: " <>
         inspect(control_table)}
    end
  end

  @doc """
  Handle disarm based on the configured `disarm_action`.

  Called by `BB.Safety.Controller` when the robot is disarmed or crashes. By
  default, disables torque on every servo on the bus — through the controller if
  it answers, and over a connection of its own if it doesn't. See "Safety" above.
  """
  @impl BB.Controller
  def disarm(opts) do
    disarm_action = Keyword.get(opts, :disarm_action, :disable_torque)
    do_disarm(disarm_action, opts)
  end

  defp do_disarm(:hold, _opts), do: :ok

  defp do_disarm(:disable_torque, opts) do
    case call_controller(opts) do
      {:answered, result} ->
        result

      {:unreachable, reason} ->
        Logger.warning(
          "Robotis controller #{inspect(Keyword.fetch!(opts, :name))} is unreachable " <>
            "(#{inspect(reason)}) - disabling torque over a connection of its own to " <>
            Keyword.fetch!(opts, :port)
        )

        disable_torque_over_own_connection(opts)
    end
  end

  # An answer is final, whatever it says: a controller that can answer holds the
  # port, and the port's lock would refuse a second connection anyway.
  defp call_controller(opts) do
    robot = Keyword.fetch!(opts, :robot)
    name = Keyword.fetch!(opts, :name)

    {:answered, BB.Process.call(robot, name, :disable_all_torque, @controller_disarm_timeout_ms)}
  rescue
    # The robot's registry stops with its root supervisor, and naming a process
    # through a registry that has gone raises rather than exits.
    error in ArgumentError -> {:unreachable, error}
  catch
    :exit, reason -> {:unreachable, reason}
  end

  # `Robotis.start_link/1` links the bus process to whoever opens it, and its
  # `init/1` crashes on a port that won't open, so the bus is opened from a
  # process that traps exits, which the caller monitors rather than links to.
  # Killing it on timeout takes the bus process, and the port with it. It carries
  # `$callers` as a `Task` would, so it traces back to the caller.
  defp disable_torque_over_own_connection(opts) do
    port = Keyword.fetch!(opts, :port)
    caller = self()
    result_ref = make_ref()
    callers = [caller | Process.get(:"$callers", [])]

    {helper, monitor_ref} =
      spawn_monitor(fn ->
        Process.put(:"$callers", callers)
        Process.flag(:trap_exit, true)
        send(caller, {result_ref, open_bus_and_disable_torque(opts)})
      end)

    receive do
      {^result_ref, result} ->
        Process.demonitor(monitor_ref, [:flush])
        result

      {:DOWN, ^monitor_ref, :process, ^helper, reason} ->
        {:error,
         %BusError{bus: port, address: nil, operation: :disable_torque, reason: {:exit, reason}}}
    after
      @own_connection_timeout_ms ->
        Process.exit(helper, :kill)
        Process.demonitor(monitor_ref, [:flush])

        {:error,
         %Timeout{
           device: port,
           operation: :disable_torque,
           timeout_ms: @own_connection_timeout_ms
         }}
    end
  end

  defp open_bus_and_disable_torque(opts) do
    deadline = System.monotonic_time(:millisecond) + @open_retry_window_ms

    with {:ok, robotis} <- open_bus(opts, deadline) do
      result =
        disable_torque(
          robotis,
          Keyword.fetch!(opts, :servo_ids),
          Keyword.fetch!(opts, :port),
          Keyword.fetch!(opts, :path)
        )

      # `:normal` would leave the UART process the bus links to running, and
      # holding the port's lock.
      GenServer.stop(robotis, :shutdown)
      result
    end
  end

  # A controller that has just died may not have let go of the port yet:
  # `Circuits.UART` locks it, and the lock goes with an OS process that exits a
  # moment after the BEAM process that owned it.
  defp open_bus(opts, deadline) do
    case start_robotis(opts) do
      {:ok, robotis} ->
        {:ok, robotis}

      {:error, reason} ->
        if System.monotonic_time(:millisecond) < deadline do
          Process.sleep(@open_retry_interval_ms)
          open_bus(opts, deadline)
        else
          {:error, %Disconnected{device: Keyword.fetch!(opts, :port), reason: reason}}
        end
    end
  end

  # The broadcast reaches servos nothing has registered — one the parameter
  # bridge has energised, say — but nothing answers a broadcast, so only the
  # acknowledged writes that follow can confirm anything. One servo failing to
  # answer doesn't stop the rest being asked.
  defp disable_torque(robotis, servo_ids, port, path) do
    Robotis.write(robotis, @broadcast_id, :torque_enable, false, false)

    servo_ids
    |> Enum.flat_map(fn id ->
      case Robotis.write(robotis, id, :torque_enable, false, true) do
        :ok ->
          []

        {:error, reason} ->
          [%BusError{bus: port, address: id, operation: :disable_torque, reason: reason}]
      end
    end)
    |> torque_disable_result(servo_ids, path)
  end

  defp torque_disable_result(_failures, [], path) do
    {:error, %DisarmFailed{component_path: path, reason: :no_servos_registered, failures: []}}
  end

  defp torque_disable_result([], _servo_ids, _path), do: :ok

  defp torque_disable_result(failures, _servo_ids, path) do
    {:error,
     %DisarmFailed{component_path: path, reason: :torque_disable_unconfirmed, failures: failures}}
  end

  @impl BB.Controller
  def init(opts) do
    bb = Keyword.fetch!(opts, :bb)
    control_table = Keyword.get(opts, :control_table, Robotis.ControlTable.XM430)
    loop_interval_ms = Keyword.get(opts, :loop_interval_ms, 10)
    status_poll_interval_ms = Keyword.get(opts, :status_poll_interval_ms, 1000)
    disarm_action = Keyword.get(opts, :disarm_action, :disable_torque)

    status_every_n_ticks =
      if status_poll_interval_ms > 0 do
        max(1, div(status_poll_interval_ms, loop_interval_ms))
      else
        0
      end

    case start_robotis(opts) do
      {:ok, robotis} ->
        servo_table = :ets.new(:servo_state, [:set, :public])

        state = %{
          bb: bb,
          robotis: robotis,
          port: Keyword.fetch!(opts, :port),
          baud_rate: Keyword.get(opts, :baud_rate, 1_000_000),
          control_table: control_table,
          name: List.last(bb.path),
          loop: BB.Loop.new(bb, clock: {:rate, 1000 / loop_interval_ms}),
          status_poll_interval_ms: status_poll_interval_ms,
          status_every_n_ticks: status_every_n_ticks,
          status_tick_counter: 0,
          disarm_action: disarm_action,
          servo_table: servo_table,
          servo_ids: [],
          last_status: %{}
        }

        register_with_safety(state)

        BB.subscribe(state.bb.robot, [:state_machine])

        Process.send_after(self(), :start_loop, 100)

        {:ok, state}

      {:error, reason} ->
        {:stop, reason}
    end
  end

  # Everything `disarm/1` needs to reach the servos with this process gone.
  # Registering again replaces the registration, so this runs each time a servo
  # joins, keeping `servo_ids` whole.
  defp register_with_safety(state) do
    BB.Safety.register(__MODULE__,
      robot: state.bb.robot,
      path: state.bb.path,
      opts: [
        robot: state.bb.robot,
        name: state.name,
        path: state.bb.path,
        disarm_action: state.disarm_action,
        port: state.port,
        baud_rate: state.baud_rate,
        control_table: state.control_table,
        servo_ids: state.servo_ids
      ]
    )
  end

  defp start_robotis(opts) do
    Robotis.start_link(
      uart_port: Keyword.fetch!(opts, :port),
      baud: Keyword.get(opts, :baud_rate, 1_000_000),
      control_table: Keyword.get(opts, :control_table, Robotis.ControlTable.XM430)
    )
  end

  # --- Handle calls ---

  @impl BB.Controller
  def handle_call(
        {:register_servo, servo_id, actuator_path, position_deadband},
        _from,
        state
      ) do
    :ets.insert(state.servo_table, {
      servo_id,
      actuator_path,
      position_deadband,
      _last_position_raw = nil,
      _present_position = nil,
      _present_temperature = nil,
      _present_voltage = nil,
      _present_current = nil,
      _hardware_error = nil,
      _pending_write = nil,
      # The actuator disables torque before it registers.
      _torque_enabled = false
    })

    servo_ids = [servo_id | state.servo_ids] |> Enum.sort() |> Enum.uniq()
    state = %{state | servo_ids: servo_ids}
    register_with_safety(state)

    {:reply, {:ok, state.servo_table}, state}
  end

  def handle_call(:disable_all_torque, _from, state) do
    {:reply, disable_torque(state.robotis, state.servo_ids, state.port, state.bb.path), state}
  end

  def handle_call({:read, servo_id, param}, _from, state) do
    result = Robotis.read(state.robotis, servo_id, param)
    {:reply, result, state}
  end

  def handle_call({:read_raw, servo_id, param}, _from, state) do
    result = Robotis.read_raw(state.robotis, servo_id, param)
    {:reply, result, state}
  end

  def handle_call({:write, servo_id, :torque_enable, value}, _from, state) do
    result = Robotis.write(state.robotis, servo_id, :torque_enable, value, true)
    cache_torque_state(state, servo_id, value, result)
    {:reply, result, state}
  end

  def handle_call({:write, servo_id, param, value}, _from, state) do
    result = Robotis.write(state.robotis, servo_id, param, value, true)
    {:reply, result, state}
  end

  def handle_call({:write_raw, servo_id, :torque_enable, value}, _from, state) do
    result = Robotis.write_raw(state.robotis, servo_id, :torque_enable, value, true)
    cache_torque_state(state, servo_id, value != 0, result)
    {:reply, result, state}
  end

  def handle_call({:write_raw, servo_id, param, value}, _from, state) do
    result = Robotis.write_raw(state.robotis, servo_id, param, value, true)
    {:reply, result, state}
  end

  def handle_call({:ping, servo_id}, _from, state) do
    result = Robotis.ping(state.robotis, servo_id)
    {:reply, result, state}
  end

  def handle_call(:ping_all, _from, state) do
    result = Robotis.ping(state.robotis)
    {:reply, result, state}
  end

  def handle_call({:fast_sync_read, servo_ids, param}, _from, state) do
    result = Robotis.fast_sync_read(state.robotis, servo_ids, param)
    {:reply, result, state}
  end

  def handle_call(:list_servos, _from, state) do
    {:reply, {:ok, state.servo_ids}, state}
  end

  def handle_call(:get_control_table, _from, state) do
    {:reply, {:ok, state.control_table}, state}
  end

  # Bring a passive servo back under power without it snapping to the goal it was
  # chasing when torque was cut. The goal registers are RAM and survive torque
  # being off, so the new goal has to land — acknowledged — before torque comes
  # back on; otherwise the servo lunges for a stale target from wherever it has
  # come to rest. `:present_position` means hold station at wherever that is.
  def handle_call({:resume_servo, servo_id, pending_write}, _from, state) do
    {:reply, resume_servo(state, servo_id, pending_write), state}
  end

  # --- Handle info ---

  @impl BB.Controller
  def handle_info(:start_loop, state) do
    {:noreply, %{state | loop: BB.Loop.arm(state.loop)}}
  end

  def handle_info(:tick, state) do
    {_dt, _skipped, loop} = BB.Loop.tick(state.loop)

    state =
      %{state | loop: loop}
      |> process_commands()
      |> read_positions()
      |> maybe_poll_status()

    {:noreply, state}
  end

  def handle_info({:bb, [:state_machine], %Message{payload: %Transition{to: :armed}}}, state) do
    enable_all_torque(state)
    {:noreply, state}
  end

  def handle_info({:bb, [:state_machine], %Message{payload: %Transition{}}}, state) do
    {:noreply, state}
  end

  # --- Control loop ---

  defp process_commands(%{servo_ids: []} = state), do: state

  defp process_commands(state) do
    entries = :ets.tab2list(state.servo_table)

    commands =
      for {id, _, _, _, _, _, _, _, _, pending_write, _} <- entries,
          pending_write != nil,
          do: {id, pending_write}

    if commands != [] do
      Enum.each(commands, fn {id, {param, value}} ->
        Robotis.write_raw(state.robotis, id, param, value, false)
      end)

      for {id, _} <- commands do
        :ets.update_element(state.servo_table, id, [{@idx_pending_write, nil}])
      end
    end

    state
  end

  defp read_positions(%{servo_ids: []} = state), do: state

  defp read_positions(state) do
    results = Robotis.fast_sync_read(state.robotis, state.servo_ids, :present_position)

    Enum.each(results, fn
      {servo_id, {:ok, position_degrees}} ->
        :ets.update_element(
          state.servo_table,
          servo_id,
          [{@idx_present_position, position_degrees}]
        )

        maybe_publish_position(state, servo_id, position_degrees)

      {servo_id, {:error, reason}} ->
        Logger.warning("Failed to read position for servo #{servo_id}: #{inspect(reason)}")
        emit_comm_error_diagnostic(state, servo_id, reason)

      other ->
        Logger.warning("Unexpected fast_sync_read result: #{inspect(other)}")
    end)

    state
  end

  defp maybe_poll_status(%{status_every_n_ticks: 0} = state), do: state

  defp maybe_poll_status(state) do
    counter = state.status_tick_counter + 1

    if counter >= state.status_every_n_ticks do
      poll_status(%{state | status_tick_counter: 0})
    else
      %{state | status_tick_counter: counter}
    end
  end

  # --- Position publishing ---

  defp maybe_publish_position(state, servo_id, position_degrees) do
    case :ets.lookup(state.servo_table, servo_id) do
      [
        {^servo_id, actuator_path, position_deadband, last_position_raw, _, _, _, _, _, _, _}
      ] ->
        if should_publish_position?(position_degrees, last_position_raw, position_deadband) do
          # Robotis returns position in degrees (0-360); centre at 180° corresponds
          # to motor zero. Convert to motor-space radians and let the transmission
          # handle the rest on the way out.
          motor_rad = (position_degrees - 180.0) * :math.pi() / 180.0
          publish_joint_state(state, actuator_path, motor_rad)

          :ets.update_element(state.servo_table, servo_id, [
            {@idx_last_position_raw, position_degrees}
          ])
        end

      [] ->
        :ok
    end
  end

  defp should_publish_position?(_position_degrees, nil, _deadband), do: true

  defp should_publish_position?(position_degrees, last, deadband) do
    position_exceeds_deadband?(position_degrees, last, deadband)
  end

  defp emit_comm_error_diagnostic(state, servo_id, reason) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.error(component, "Communication error reading position",
      values: %{servo_id: servo_id, reason: inspect(reason)}
    )
  end

  defp position_exceeds_deadband?(position_degrees, last, deadband) do
    deadband_degrees = deadband * 360.0 / @position_resolution
    abs(position_degrees - last) >= deadband_degrees
  end

  defp publish_joint_state(state, actuator_path, motor_position) do
    joint_name = joint_name_from_path(actuator_path)

    {:ok, motor_msg} =
      Message.new(JointState, joint_name,
        names: [joint_name],
        positions: [motor_position]
      )

    joint_msg = BB.Actuator.to_joint_space(state.bb.robot, actuator_path, motor_msg)
    BB.publish(state.bb.robot, [:sensor, state.name, joint_name], joint_msg)
  end

  defp joint_name_from_path(actuator_path) do
    actuator_path |> Enum.reverse() |> Enum.at(1)
  end

  # --- Torque ---

  defp resume_servo(state, servo_id, :present_position) do
    case Robotis.read_raw(state.robotis, servo_id, :present_position) do
      {:ok, present_position} ->
        resume_servo(state, servo_id, {:goal_position, present_position})

      {:error, reason} ->
        {:error, reason}
    end
  end

  defp resume_servo(state, servo_id, {param, value}) do
    with :ok <- Robotis.write_raw(state.robotis, servo_id, param, value, true),
         :ok <- Robotis.write(state.robotis, servo_id, :torque_enable, true, true) do
      # The goal has been written directly, so anything the actuator left pending
      # for the next tick is already spent.
      :ets.update_element(state.servo_table, servo_id, [
        {@idx_pending_write, nil},
        {@idx_torque_enabled, true}
      ])

      :ok
    end
  end

  defp cache_torque_state(_state, _servo_id, _enabled?, {:error, _reason}), do: false

  # An actuator disables torque before it registers, so the row may not exist yet
  # — `update_element/3` reports that with `false` rather than raising.
  defp cache_torque_state(state, servo_id, enabled?, :ok),
    do: :ets.update_element(state.servo_table, servo_id, [{@idx_torque_enabled, enabled?}])

  # --- Arming ---

  defp enable_all_torque(%{servo_ids: []}), do: :ok

  defp enable_all_torque(state) do
    servo_ids = state.servo_ids

    # Read current positions so we can set goals before enabling torque
    results = Robotis.fast_sync_read(state.robotis, servo_ids, :present_position)

    Enum.each(results, fn
      {id, {:ok, _position}} ->
        case Robotis.read_raw(state.robotis, id, :present_position) do
          {:ok, raw_pos} ->
            Robotis.write_raw(state.robotis, id, :goal_position, raw_pos, false)

          {:error, reason} ->
            Logger.warning("Servo #{id} read position failed before arming: #{inspect(reason)}")
        end

      {id, {:error, reason}} ->
        Logger.warning("Servo #{id} sync_read failed before arming: #{inspect(reason)}")
    end)

    values = Enum.map(servo_ids, fn id -> {id, true} end)
    result = Robotis.sync_write(state.robotis, :torque_enable, values)

    Enum.each(servo_ids, fn id ->
      :ets.update_element(state.servo_table, id, [{@idx_torque_enabled, true}])
    end)

    result
  end

  # --- Status polling ---

  defp poll_status(%{servo_ids: []} = state), do: state

  defp poll_status(state) do
    servo_ids = state.servo_ids

    temp_results = Robotis.fast_sync_read(state.robotis, servo_ids, :present_temperature)
    voltage_results = Robotis.fast_sync_read(state.robotis, servo_ids, :present_input_voltage)
    current_results = Robotis.fast_sync_read(state.robotis, servo_ids, :present_current)
    error_results = Robotis.fast_sync_read(state.robotis, servo_ids, :hardware_error_status)

    new_last_status =
      Enum.reduce(servo_ids, state.last_status, fn servo_id, acc ->
        status =
          build_status(servo_id, temp_results, voltage_results, current_results, error_results)

        write_servo_status(state.servo_table, servo_id, status)

        last = Map.get(acc, servo_id)

        if status_changed?(status, last) do
          publish_servo_status(state, servo_id, status)
          maybe_report_hardware_error(state, servo_id, status, last)
          emit_status_diagnostics(state, servo_id, status, last)
          Map.put(acc, servo_id, status)
        else
          acc
        end
      end)

    %{state | last_status: new_last_status}
  end

  defp write_servo_status(table, servo_id, status) do
    :ets.update_element(table, servo_id, [
      {@idx_present_temperature, status.temperature},
      {@idx_present_voltage, status.voltage},
      {@idx_present_current, status.current},
      {@idx_hardware_error, status.hardware_error}
    ])
  end

  defp build_status(servo_id, temp_results, voltage_results, current_results, error_results) do
    %{
      temperature: get_status_value(temp_results, servo_id),
      voltage: get_status_value(voltage_results, servo_id),
      current: get_status_value(current_results, servo_id),
      hardware_error: get_status_value(error_results, servo_id)
    }
  end

  defp get_status_value(results, servo_id) do
    case Enum.find(results, fn {id, _} -> id == servo_id end) do
      {_, {:ok, value}} -> value
      _ -> nil
    end
  end

  # Deadbands for status values to avoid publishing on noise
  @temp_deadband 1.0
  @voltage_deadband 0.1
  @current_deadband 0.01

  defp status_changed?(_status, nil), do: true

  defp status_changed?(status, last) do
    temp_changed?(status.temperature, last.temperature) or
      voltage_changed?(status.voltage, last.voltage) or
      current_changed?(status.current, last.current) or
      status.hardware_error != last.hardware_error
  end

  defp temp_changed?(nil, _), do: false
  defp temp_changed?(_, nil), do: true
  defp temp_changed?(new, old), do: abs(new - old) >= @temp_deadband

  defp voltage_changed?(nil, _), do: false
  defp voltage_changed?(_, nil), do: true
  defp voltage_changed?(new, old), do: abs(new - old) >= @voltage_deadband

  defp current_changed?(nil, _), do: false
  defp current_changed?(_, nil), do: true
  defp current_changed?(new, old), do: abs(new - old) >= @current_deadband

  defp publish_servo_status(state, servo_id, status) do
    case ServoStatus.new(state.name,
           servo_id: servo_id,
           temperature: status.temperature || 0.0,
           voltage: status.voltage || 0.0,
           current: status.current || 0.0,
           hardware_error: status.hardware_error
         ) do
      {:ok, msg} ->
        BB.publish(state.bb.robot, [:sensor, state.name, :servo_status], msg)

      {:error, reason} ->
        Logger.warning("Failed to create ServoStatus message: #{inspect(reason)}")
    end
  end

  # --- Diagnostics ---

  defp get_joint_name(state, servo_id) do
    case :ets.lookup(state.servo_table, servo_id) do
      [{^servo_id, actuator_path, _, _, _, _, _, _, _, _, _}] ->
        joint_name_from_path(actuator_path)

      [] ->
        String.to_atom("servo_#{servo_id}")
    end
  end

  defp emit_status_diagnostics(state, servo_id, status, last) do
    emit_temperature_diagnostic(state, servo_id, status.temperature, last)
    emit_voltage_diagnostic(state, servo_id, status.voltage, last)
  end

  defp emit_temperature_diagnostic(_state, _servo_id, nil, _last), do: :ok

  defp emit_temperature_diagnostic(state, servo_id, temp, last) do
    last_temp = if last, do: last.temperature, else: nil
    temp_level = temp_diagnostic_level(temp, last_temp)
    emit_temp_diagnostic_for_level(temp_level, state, servo_id, temp)
  end

  defp temp_diagnostic_level(temp, last_temp) do
    crossed_error? = crossed_threshold?(temp, last_temp, @temp_error_threshold, :up)
    crossed_warning? = crossed_threshold?(temp, last_temp, @temp_warning_threshold, :up)
    recovered? = crossed_threshold?(temp, last_temp, @temp_warning_threshold, :down)

    cond do
      crossed_error? -> :error
      crossed_warning? -> :warn
      recovered? -> :ok
      true -> nil
    end
  end

  defp emit_temp_diagnostic_for_level(nil, _state, _servo_id, _temp), do: :ok

  defp emit_temp_diagnostic_for_level(:error, state, servo_id, temp) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.error(component, "Temperature critical",
      values: %{temperature: temp, threshold: @temp_error_threshold, servo_id: servo_id}
    )
  end

  defp emit_temp_diagnostic_for_level(:warn, state, servo_id, temp) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.warn(component, "Temperature elevated",
      values: %{temperature: temp, threshold: @temp_warning_threshold, servo_id: servo_id}
    )
  end

  defp emit_temp_diagnostic_for_level(:ok, state, servo_id, temp) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.ok(component, "Temperature normal",
      values: %{temperature: temp, servo_id: servo_id}
    )
  end

  defp emit_voltage_diagnostic(_state, _servo_id, nil, _last), do: :ok

  defp emit_voltage_diagnostic(state, servo_id, voltage, last) do
    last_voltage = if last, do: last.voltage, else: nil
    voltage_level = voltage_diagnostic_level(voltage, last_voltage)
    emit_voltage_diagnostic_for_level(voltage_level, state, servo_id, voltage)
  end

  defp voltage_diagnostic_level(voltage, last_voltage) do
    crossed_low? = crossed_threshold?(voltage, last_voltage, @voltage_low_threshold, :down)
    crossed_high? = crossed_threshold?(voltage, last_voltage, @voltage_high_threshold, :up)
    recovered? = voltage_recovered?(voltage, last_voltage)

    cond do
      crossed_low? -> :warn_low
      crossed_high? -> :warn_high
      recovered? -> :ok
      true -> nil
    end
  end

  defp voltage_recovered?(_voltage, nil), do: false

  defp voltage_recovered?(voltage, last_voltage) do
    voltage_ok? = voltage >= @voltage_low_threshold and voltage <= @voltage_high_threshold

    last_voltage_ok? =
      last_voltage >= @voltage_low_threshold and last_voltage <= @voltage_high_threshold

    voltage_ok? and not last_voltage_ok?
  end

  defp emit_voltage_diagnostic_for_level(nil, _state, _servo_id, _voltage), do: :ok

  defp emit_voltage_diagnostic_for_level(:warn_low, state, servo_id, voltage) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.warn(component, "Voltage low",
      values: %{voltage: voltage, threshold: @voltage_low_threshold, servo_id: servo_id}
    )
  end

  defp emit_voltage_diagnostic_for_level(:warn_high, state, servo_id, voltage) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.warn(component, "Voltage high",
      values: %{voltage: voltage, threshold: @voltage_high_threshold, servo_id: servo_id}
    )
  end

  defp emit_voltage_diagnostic_for_level(:ok, state, servo_id, voltage) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.ok(component, "Voltage normal", values: %{voltage: voltage, servo_id: servo_id})
  end

  defp crossed_threshold?(value, nil, threshold, :up), do: value >= threshold
  defp crossed_threshold?(value, nil, threshold, :down), do: value < threshold

  defp crossed_threshold?(value, last, threshold, :up),
    do: value >= threshold and last < threshold

  defp crossed_threshold?(value, last, threshold, :down),
    do: value < threshold and last >= threshold

  defp maybe_report_hardware_error(_state, _servo_id, %{hardware_error: nil}, _last), do: :ok
  defp maybe_report_hardware_error(_state, _servo_id, %{hardware_error: 0}, _last), do: :ok

  defp maybe_report_hardware_error(state, servo_id, %{hardware_error: error}, nil) do
    report_hardware_error(state, servo_id, error)
  end

  defp maybe_report_hardware_error(state, servo_id, %{hardware_error: error}, %{
         hardware_error: last_error
       })
       when error != last_error do
    report_hardware_error(state, servo_id, error)
  end

  defp maybe_report_hardware_error(_state, _servo_id, _status, _last), do: :ok

  defp report_hardware_error(state, servo_id, error) do
    joint_name = get_joint_name(state, servo_id)
    path = state.bb.path ++ [joint_name]
    alert = HardwareAlert.from_bits(servo_id, error)

    BB.Safety.report_error(state.bb.robot, path, alert)

    component = [state.bb.robot | path]

    Diagnostic.error(component, "Hardware error detected",
      values: %{servo_id: servo_id, error_bits: error, alerts: alert.alerts}
    )
  end

  @impl BB.Controller
  def terminate(_reason, state) do
    BB.Loop.cancel(state.loop)

    # Unlinked first, or its `:shutdown` would reach this process too. `:normal`
    # would leave the UART process `Robotis` links to running, and holding the
    # port's lock against this controller's replacement and `disarm/1` alike.
    if Process.alive?(state.robotis) do
      Process.unlink(state.robotis)
      GenServer.stop(state.robotis, :shutdown)
    end

    :ok
  end
end
