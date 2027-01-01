# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.Robotis.ControllerTest do
  use ExUnit.Case, async: true
  use Mimic

  alias BB.Error.Hardware.BusError
  alias BB.Error.Hardware.Disconnected
  alias BB.Error.Safety.DisarmFailed
  alias BB.Servo.Robotis.Controller
  alias BB.Servo.Robotis.Message.ServoStatus

  @controller_name :test_dynamixel
  @port "/dev/ttyUSB0"

  defp default_bb_context do
    %{robot: TestRobot, path: [@controller_name], name: @controller_name}
  end

  defp stub_robotis_success do
    stub(Robotis, :start_link, fn _opts -> {:ok, self()} end)
    stub(BB.Safety, :register, fn _module, _opts -> :ok end)
    stub(BB, :subscribe, fn _robot, _path -> :ok end)
  end

  defp init_controller(extra_opts \\ []) do
    opts = [bb: default_bb_context(), port: "/dev/ttyUSB0"] ++ extra_opts
    {:ok, state} = Controller.init(opts)
    state
  end

  defp disarm_opts(overrides \\ []) do
    Keyword.merge(
      [
        port: @port,
        baud_rate: 57_600,
        control_table: Robotis.ControlTable.XL330,
        robot: TestRobot,
        name: @controller_name,
        path: [@controller_name],
        disarm_action: :disable_torque,
        servo_ids: [1, 2, 3]
      ],
      overrides
    )
  end

  # Stands in for the `Robotis` process `disarm/1` opens: it has to answer
  # `GenServer.stop/2`, which a bare `spawn` doesn't.
  defp start_fake_bus do
    {:ok, bus} = Agent.start(fn -> nil end)
    bus
  end

  defp expect_bus_opened(bus) do
    test_pid = self()

    expect(Robotis, :start_link, fn opts ->
      send(test_pid, {:bus_opened, opts})
      {:ok, bus}
    end)
  end

  defp record_torque_writes(bus, failing_ids \\ []) do
    test_pid = self()

    stub(Robotis, :write, fn ^bus, id, :torque_enable, false, await? ->
      send(test_pid, {:torque_off, id, await?})
      if id in failing_ids, do: {:error, :no_response}, else: :ok
    end)
  end

  defp assert_torque_disabled(servo_ids) do
    assert_receive {:torque_off, 0xFE, false}

    for id <- servo_ids do
      assert_receive {:torque_off, ^id, true}
    end
  end

  # A robot whose registry is running but has no controller in it — the state a
  # topology failure leaves behind.
  defp start_robot_without_controller(robot) do
    start_supervised!({Registry, keys: :unique, name: BB.Process.registry_name(robot)})
    robot
  end

  defp validate_options(opts) do
    Spark.Options.validate([port: "/dev/ttyUSB0"] ++ opts, Controller.options_schema())
  end

  defp pending_write(state, servo_id) do
    [{^servo_id, _, _, _, _, _, _, _, _, pending_write, _}] =
      :ets.lookup(state.servo_table, servo_id)

    pending_write
  end

  defp torque_enabled(state, servo_id) do
    [{^servo_id, _, _, _, _, _, _, _, _, _, torque_enabled}] =
      :ets.lookup(state.servo_table, servo_id)

    torque_enabled
  end

  describe "options_schema/0" do
    test "accepts the supported control tables" do
      for control_table <- [Robotis.ControlTable.XM430, Robotis.ControlTable.XL330] do
        assert {:ok, opts} = validate_options(control_table: control_table)
        assert opts[:control_table] == control_table
      end
    end

    test "rejects the XL320 control table" do
      assert {:error, error} = validate_options(control_table: Robotis.ControlTable.XL320)

      assert %Spark.Options.ValidationError{key: :control_table} = error
      assert Exception.message(error) =~ "XL320 is not supported"
    end

    test "rejects anything that doesn't implement the control table behaviour" do
      for control_table <- [Enum, Robotis.ControlTable.NoSuchTable, "XM430"] do
        assert {:error, %Spark.Options.ValidationError{key: :control_table}} =
                 validate_options(control_table: control_table)
      end
    end
  end

  describe "init/1" do
    test "succeeds with valid options" do
      stub_robotis_success()

      opts = [
        bb: default_bb_context(),
        port: "/dev/ttyUSB0",
        baud_rate: 1_000_000,
        control_table: Robotis.ControlTable.XM430
      ]

      assert {:ok, state} = Controller.init(opts)

      assert state.control_table == Robotis.ControlTable.XM430
      assert state.name == @controller_name
      assert is_reference(state.servo_table)
    end

    test "uses default baud rate and control table" do
      stub_robotis_success()

      opts = [bb: default_bb_context(), port: "/dev/ttyUSB0"]

      assert {:ok, state} = Controller.init(opts)

      assert state.control_table == Robotis.ControlTable.XM430
    end

    test "starts Robotis GenServer with correct options" do
      test_pid = self()

      expect(Robotis, :start_link, fn opts ->
        send(test_pid, {:robotis_opts, opts})
        {:ok, spawn(fn -> :timer.sleep(:infinity) end)}
      end)

      stub(BB.Safety, :register, fn _module, _opts -> :ok end)
      stub(BB, :subscribe, fn _robot, _path -> :ok end)

      opts = [
        bb: default_bb_context(),
        port: "/dev/ttyUSB0",
        baud_rate: 115_200,
        control_table: Robotis.ControlTable.XL330
      ]

      {:ok, _state} = Controller.init(opts)

      assert_receive {:robotis_opts, robotis_opts}
      assert robotis_opts[:uart_port] == "/dev/ttyUSB0"
      assert robotis_opts[:baud] == 115_200
      assert robotis_opts[:control_table] == Robotis.ControlTable.XL330
    end

    test "registers with safety system" do
      stub(Robotis, :start_link, fn _opts -> {:ok, self()} end)
      stub(BB, :subscribe, fn _robot, _path -> :ok end)

      test_pid = self()

      expect(BB.Safety, :register, fn module, opts ->
        send(test_pid, {:safety_registered, module, opts})
        :ok
      end)

      opts = [bb: default_bb_context(), port: "/dev/ttyUSB0"]

      {:ok, _state} = Controller.init(opts)

      assert_receive {:safety_registered, Controller, safety_opts}
      assert safety_opts[:robot] == TestRobot
      assert safety_opts[:path] == [@controller_name]

      disarm_opts = Keyword.get(safety_opts, :opts)
      assert disarm_opts[:robot] == TestRobot
      assert disarm_opts[:name] == @controller_name
      assert disarm_opts[:path] == [@controller_name]
      assert disarm_opts[:disarm_action] == :disable_torque
      assert disarm_opts[:servo_ids] == []
    end

    test "registers everything disarm/1 needs to reopen the bus itself" do
      stub(Robotis, :start_link, fn _opts -> {:ok, self()} end)
      stub(BB, :subscribe, fn _robot, _path -> :ok end)

      test_pid = self()

      expect(BB.Safety, :register, fn _module, opts ->
        send(test_pid, {:disarm_opts, opts[:opts]})
        :ok
      end)

      {:ok, _state} =
        Controller.init(
          bb: default_bb_context(),
          port: "/dev/ttyACM1",
          baud_rate: 57_600,
          control_table: Robotis.ControlTable.XL330
        )

      assert_receive {:disarm_opts, disarm_opts}
      assert disarm_opts[:port] == "/dev/ttyACM1"
      assert disarm_opts[:baud_rate] == 57_600
      assert disarm_opts[:control_table] == Robotis.ControlTable.XL330

      refute Keyword.has_key?(disarm_opts, :robotis),
             "the Robotis process dies with the controller, so it is no use to disarm/1"
    end

    test "raises when port not provided" do
      opts = [bb: default_bb_context()]
      assert_raise KeyError, fn -> Controller.init(opts) end
    end

    test "computes status_every_n_ticks from intervals" do
      stub_robotis_success()

      assert {:ok, state} =
               Controller.init(
                 bb: default_bb_context(),
                 port: "/dev/ttyUSB0",
                 loop_interval_ms: 10,
                 status_poll_interval_ms: 1000
               )

      assert state.status_every_n_ticks == 100

      assert {:ok, state} =
               Controller.init(
                 bb: default_bb_context(),
                 port: "/dev/ttyUSB0",
                 loop_interval_ms: 10,
                 status_poll_interval_ms: 0
               )

      assert state.status_every_n_ticks == 0
    end
  end

  describe "handle_call/3" do
    setup do
      robotis_pid = spawn(fn -> :timer.sleep(:infinity) end)
      stub(Robotis, :start_link, fn _opts -> {:ok, robotis_pid} end)
      stub(BB.Safety, :register, fn _module, _opts -> :ok end)
      stub(BB, :subscribe, fn _robot, _path -> :ok end)

      state = init_controller()

      {:ok, state: state, robotis_pid: robotis_pid}
    end

    test "forwards read to Robotis", %{state: state, robotis_pid: robotis_pid} do
      expect(Robotis, :read, fn ^robotis_pid, 1, :present_position ->
        {:ok, 2048}
      end)

      assert {:reply, {:ok, 2048}, _new_state} =
               Controller.handle_call({:read, 1, :present_position}, self(), state)
    end

    test "forwards write to Robotis with await", %{state: state, robotis_pid: robotis_pid} do
      expect(Robotis, :write, fn ^robotis_pid, 1, :goal_position, 2048, true ->
        :ok
      end)

      assert {:reply, :ok, _new_state} =
               Controller.handle_call({:write, 1, :goal_position, 2048}, self(), state)
    end

    test "forwards ping to Robotis", %{state: state, robotis_pid: robotis_pid} do
      expect(Robotis, :ping, fn ^robotis_pid, 1 ->
        {:ok, %{model: 1020}}
      end)

      assert {:reply, {:ok, %{model: 1020}}, _state} =
               Controller.handle_call({:ping, 1}, self(), state)
    end

    test "forwards ping_all to Robotis", %{state: state, robotis_pid: robotis_pid} do
      expect(Robotis, :ping, fn ^robotis_pid ->
        [{:ok, 1, %{model: 1020}}]
      end)

      assert {:reply, [{:ok, 1, %{model: 1020}}], _state} =
               Controller.handle_call(:ping_all, self(), state)
    end

    test "list_servos returns empty list initially", %{state: state} do
      assert {:reply, {:ok, []}, _state} =
               Controller.handle_call(:list_servos, self(), state)
    end

    test "get_control_table returns the control table", %{state: state} do
      assert {:reply, {:ok, Robotis.ControlTable.XM430}, _state} =
               Controller.handle_call(:get_control_table, self(), state)
    end

    test "register_servo inserts into ETS and returns table ref", %{state: state} do
      {:reply, {:ok, table}, state} =
        Controller.handle_call({:register_servo, 1, [:joint1, :servo], 2}, self(), state)

      assert is_reference(table)
      assert state.servo_ids == [1]

      [{1, actuator_path, deadband, last_pos, _, _, _, _, _, goal, torque_enabled}] =
        :ets.lookup(table, 1)

      assert actuator_path == [:joint1, :servo]
      assert deadband == 2
      assert last_pos == nil
      assert goal == nil
      assert torque_enabled == false
    end

    test "register_servo re-registers the safety handler with the servo list so far",
         %{state: state} do
      test_pid = self()

      stub(BB.Safety, :register, fn Controller, opts ->
        send(test_pid, {:registered, opts[:path], opts[:opts][:servo_ids]})
        :ok
      end)

      {:reply, {:ok, _table}, state} =
        Controller.handle_call({:register_servo, 2, [:joint2, :servo], 2}, self(), state)

      assert_receive {:registered, [@controller_name], [2]}

      {:reply, {:ok, _table}, _state} =
        Controller.handle_call({:register_servo, 1, [:joint1, :servo], 2}, self(), state)

      assert_receive {:registered, [@controller_name], [1, 2]}
    end

    test "disable_all_torque broadcasts torque off, then confirms it with every servo",
         %{state: state, robotis_pid: robotis_pid} do
      {:reply, {:ok, _table}, state} =
        Controller.handle_call({:register_servo, 1, [:joint1, :servo], 2}, self(), state)

      {:reply, {:ok, _table}, state} =
        Controller.handle_call({:register_servo, 2, [:joint2, :servo], 2}, self(), state)

      record_torque_writes(robotis_pid)

      assert {:reply, :ok, _state} = Controller.handle_call(:disable_all_torque, self(), state)

      assert_torque_disabled([1, 2])
    end

    test "disable_all_torque reports a servo that doesn't acknowledge, after trying the rest",
         %{state: state, robotis_pid: robotis_pid} do
      state =
        Enum.reduce([1, 2, 3], state, fn id, state ->
          {:reply, {:ok, _table}, state} =
            Controller.handle_call({:register_servo, id, [:joint, :servo], 2}, self(), state)

          state
        end)

      record_torque_writes(robotis_pid, [2])

      assert {:reply, {:error, %DisarmFailed{failures: [%BusError{address: 2}]}}, _state} =
               Controller.handle_call(:disable_all_torque, self(), state)

      assert_torque_disabled([1, 2, 3])
    end

    test "disable_all_torque broadcasts, but reports that no servos are registered",
         %{state: state, robotis_pid: robotis_pid} do
      record_torque_writes(robotis_pid)

      assert {:reply, {:error, %DisarmFailed{reason: :no_servos_registered}}, _state} =
               Controller.handle_call(:disable_all_torque, self(), state)

      assert_receive {:torque_off, 0xFE, false}
    end

    test "list_servos returns registered servo IDs", %{state: state} do
      {:reply, {:ok, _table}, state} =
        Controller.handle_call({:register_servo, 1, [:joint1, :servo], 2}, self(), state)

      {:reply, {:ok, _table}, state} =
        Controller.handle_call({:register_servo, 2, [:joint2, :servo], 2}, self(), state)

      assert {:reply, {:ok, servo_ids}, _state} =
               Controller.handle_call(:list_servos, self(), state)

      assert servo_ids == [1, 2]
    end
  end

  describe "resume_servo" do
    setup do
      robotis_pid = spawn(fn -> :timer.sleep(:infinity) end)
      stub(Robotis, :start_link, fn _opts -> {:ok, robotis_pid} end)
      stub(BB.Safety, :register, fn _module, _opts -> :ok end)
      stub(BB, :subscribe, fn _robot, _path -> :ok end)

      {:reply, {:ok, _table}, state} =
        Controller.handle_call(
          {:register_servo, 1, [:joint1, :servo], 2},
          self(),
          init_controller()
        )

      {:ok, state: state, robotis_pid: robotis_pid}
    end

    test "lands the goal before torque comes back on", %{state: state} do
      test_pid = self()

      stub(Robotis, :write_raw, fn _pid, 1, :goal_position, 2700, true ->
        send(test_pid, {:bus, :goal})
        :ok
      end)

      stub(Robotis, :write, fn _pid, 1, :torque_enable, true, true ->
        send(test_pid, {:bus, :torque})
        :ok
      end)

      assert {:reply, :ok, _state} =
               Controller.handle_call({:resume_servo, 1, {:goal_position, 2700}}, self(), state)

      # Unbound matches take the oldest message, so this asserts the order: the
      # goal must be acknowledged first, or the servo lunges for a stale one.
      assert_receive {:bus, first}
      assert_receive {:bus, second}
      assert [first, second] == [:goal, :torque]
    end

    test "records torque on and spends the pending goal", %{state: state} do
      :ets.update_element(state.servo_table, 1, [{10, {:goal_position, 1396}}])

      stub(Robotis, :write_raw, fn _pid, 1, :goal_position, 2700, true -> :ok end)
      stub(Robotis, :write, fn _pid, 1, :torque_enable, true, true -> :ok end)

      {:reply, :ok, _state} =
        Controller.handle_call({:resume_servo, 1, {:goal_position, 2700}}, self(), state)

      assert pending_write(state, 1) == nil
      assert torque_enabled(state, 1) == true
    end

    test "holds station at the present position when asked for one", %{state: state} do
      test_pid = self()

      stub(Robotis, :read_raw, fn _pid, 1, :present_position -> {:ok, 1800} end)

      stub(Robotis, :write_raw, fn _pid, 1, :goal_position, goal, true ->
        send(test_pid, {:goal, goal})
        :ok
      end)

      stub(Robotis, :write, fn _pid, 1, :torque_enable, true, true -> :ok end)

      assert {:reply, :ok, _state} =
               Controller.handle_call({:resume_servo, 1, :present_position}, self(), state)

      assert_receive {:goal, 1800}
    end

    test "leaves torque off when the goal write is refused", %{state: state} do
      stub(Robotis, :write_raw, fn _pid, 1, :goal_position, _goal, true -> {:error, :timeout} end)

      assert {:reply, {:error, error}, _state} =
               Controller.handle_call({:resume_servo, 1, {:goal_position, 2700}}, self(), state)

      assert %BusError{bus: @port, address: 1, operation: :resume_servo, reason: :timeout} =
               error

      assert torque_enabled(state, 1) == false
    end

    test "reports a refused torque-on as a resume that failed", %{state: state} do
      stub(Robotis, :write_raw, fn _pid, 1, :goal_position, 2700, true -> :ok end)
      stub(Robotis, :write, fn _pid, 1, :torque_enable, true, true -> {:error, :no_response} end)

      assert {:reply, {:error, error}, _state} =
               Controller.handle_call({:resume_servo, 1, {:goal_position, 2700}}, self(), state)

      assert %BusError{bus: @port, address: 1, operation: :resume_servo, reason: :no_response} =
               error
    end

    test "reports a failed present-position read", %{state: state} do
      stub(Robotis, :read_raw, fn _pid, 1, :present_position -> {:error, :timeout} end)
      reject(&Robotis.write_raw/5)

      assert {:reply, {:error, error}, _state} =
               Controller.handle_call({:resume_servo, 1, :present_position}, self(), state)

      assert %BusError{bus: @port, address: 1, operation: :resume_servo, reason: :timeout} =
               error
    end
  end

  describe "torque state cache" do
    setup do
      robotis_pid = spawn(fn -> :timer.sleep(:infinity) end)
      stub(Robotis, :start_link, fn _opts -> {:ok, robotis_pid} end)
      stub(BB.Safety, :register, fn _module, _opts -> :ok end)
      stub(BB, :subscribe, fn _robot, _path -> :ok end)

      {:reply, {:ok, _table}, state} =
        Controller.handle_call(
          {:register_servo, 1, [:joint1, :servo], 2},
          self(),
          init_controller()
        )

      {:ok, state: state}
    end

    test "follows torque written through the controller", %{state: state} do
      stub(Robotis, :write, fn _pid, 1, :torque_enable, _value, true -> :ok end)

      Controller.handle_call({:write, 1, :torque_enable, true}, self(), state)
      assert torque_enabled(state, 1) == true

      Controller.handle_call({:write, 1, :torque_enable, false}, self(), state)
      assert torque_enabled(state, 1) == false
    end

    test "follows raw torque writes", %{state: state} do
      stub(Robotis, :write_raw, fn _pid, 1, :torque_enable, _value, true -> :ok end)

      Controller.handle_call({:write_raw, 1, :torque_enable, 1}, self(), state)
      assert torque_enabled(state, 1) == true

      Controller.handle_call({:write_raw, 1, :torque_enable, 0}, self(), state)
      assert torque_enabled(state, 1) == false
    end

    test "is left alone when the write is refused", %{state: state} do
      stub(Robotis, :write, fn _pid, 1, :torque_enable, _value, true -> {:error, :timeout} end)

      assert {:reply, {:error, error}, _state} =
               Controller.handle_call({:write, 1, :torque_enable, true}, self(), state)

      assert %BusError{bus: @port, address: 1, operation: :enable_torque, reason: :timeout} =
               error

      assert torque_enabled(state, 1) == false
    end

    test "reports a refused torque cut as a bus error naming the port", %{state: state} do
      :ets.update_element(state.servo_table, 1, [{11, true}])
      stub(Robotis, :write_raw, fn _pid, 1, :torque_enable, 0, true -> {:error, :no_response} end)

      assert {:reply, {:error, error}, _state} =
               Controller.handle_call({:write_raw, 1, :torque_enable, 0}, self(), state)

      assert %BusError{bus: @port, address: 1, operation: :disable_torque, reason: :no_response} =
               error

      assert torque_enabled(state, 1) == true
    end

    test "records torque on for every servo when the robot arms", %{state: state} do
      stub(Robotis, :fast_sync_read, fn _pid, [1], :present_position -> [{1, {:ok, 180.0}}] end)
      stub(Robotis, :read_raw, fn _pid, 1, :present_position -> {:ok, 2048} end)
      stub(Robotis, :write_raw, fn _pid, 1, :goal_position, 2048, false -> :ok end)
      stub(Robotis, :sync_write, fn _pid, :torque_enable, [{1, true}] -> :ok end)

      armed = %BB.Message{payload: %BB.StateMachine.Transition{from: :disarmed, to: :armed}}

      assert {:noreply, _state} =
               Controller.handle_info({:bb, [:state_machine], armed}, state)

      assert torque_enabled(state, 1) == true
    end
  end

  describe "tick loop" do
    setup do
      robotis_pid = spawn(fn -> :timer.sleep(:infinity) end)
      stub(Robotis, :start_link, fn _opts -> {:ok, robotis_pid} end)
      stub(BB.Safety, :register, fn _module, _opts -> :ok end)
      stub(BB, :subscribe, fn _robot, _path -> :ok end)
      stub(BB.Actuator, :to_joint_space, fn _robot, _path, msg -> msg end)

      state = init_controller()

      {:reply, {:ok, _table}, state} =
        Controller.handle_call({:register_servo, 1, [:joint1, :servo], 2}, self(), state)

      {:ok, state: state, robotis_pid: robotis_pid}
    end

    test "processes pending commands from ETS", %{state: state, robotis_pid: robotis_pid} do
      :ets.update_element(state.servo_table, 1, [{10, {:goal_position, 2048}}])

      expect(Robotis, :write_raw, fn ^robotis_pid, 1, :goal_position, 2048, false -> :ok end)
      stub(Robotis, :fast_sync_read, fn _pid, _ids, _param -> [{1, {:ok, 180.0}}] end)
      stub(BB, :publish, fn _robot, _path, _msg -> :ok end)

      assert {:noreply, _state} = Controller.handle_info(:tick, state)

      [{1, _, _, _, _, _, _, _, _, goal, _}] = :ets.lookup(state.servo_table, 1)
      assert goal == nil
    end

    test "skips commands when no goals pending", %{state: state} do
      reject(&Robotis.write_raw/5)
      stub(Robotis, :fast_sync_read, fn _pid, _ids, _param -> [{1, {:ok, 180.0}}] end)
      stub(BB, :publish, fn _robot, _path, _msg -> :ok end)

      assert {:noreply, _state} = Controller.handle_info(:tick, state)
    end

    test "reads positions and publishes joint state", %{state: state} do
      test_pid = self()

      stub(Robotis, :fast_sync_read, fn _pid, [1], :present_position ->
        [{1, {:ok, 190.0}}]
      end)

      expect(BB, :publish, fn TestRobot, [:sensor, @controller_name, :joint1], msg ->
        send(test_pid, {:published, msg})
        :ok
      end)

      assert {:noreply, _state} = Controller.handle_info(:tick, state)

      assert_receive {:published, %BB.Message{payload: %BB.Message.Sensor.JointState{}}}
    end

    test "updates present_position in ETS", %{state: state} do
      stub(Robotis, :fast_sync_read, fn _pid, _ids, _param -> [{1, {:ok, 195.0}}] end)
      stub(BB, :publish, fn _robot, _path, _msg -> :ok end)

      Controller.handle_info(:tick, state)

      [{1, _, _, _, present_pos, _, _, _, _, _, _}] = :ets.lookup(state.servo_table, 1)
      assert present_pos == 195.0
    end
  end

  describe "status polling" do
    setup do
      test_pid = self()

      stub_robotis_success()
      stub(BB.Actuator, :to_joint_space, fn _robot, _path, msg -> msg end)

      stub(BB, :publish, fn TestRobot, path, msg ->
        send(test_pid, {:published, path, msg})
        :ok
      end)

      state = init_controller(loop_interval_ms: 10, status_poll_interval_ms: 10)

      {:reply, {:ok, _table}, state} =
        Controller.handle_call(
          {:register_servo, 3, [:base, :shoulder, :servo], 2},
          self(),
          state
        )

      {:ok, state: state}
    end

    defp stub_status_registers(registers) do
      stub(Robotis, :fast_sync_read, fn _pid, [3], param ->
        [{3, register_result(Map.fetch!(registers, param))}]
      end)
    end

    defp register_result({:error, _reason} = error), do: error
    defp register_result(value), do: {:ok, value}

    test "publishes each servo's status at its joint's path, framed by the joint", %{
      state: state
    } do
      stub_status_registers(%{
        present_position: 180.0,
        present_temperature: 45,
        present_input_voltage: 12.0,
        present_current: 0.5,
        hardware_error_status: 0
      })

      Controller.handle_info(:tick, state)

      assert_receive {:published, [:sensor, @controller_name, :shoulder],
                      %BB.Message{frame_id: :shoulder, payload: %ServoStatus{servo_id: 3}}}
    end

    test "reports SI values, and keeps the same values in the servo table", %{state: state} do
      stub_status_registers(%{
        present_position: 180.0,
        present_temperature: 45,
        present_input_voltage: 12.1,
        present_current: 0.5,
        hardware_error_status: 0
      })

      Controller.handle_info(:tick, state)

      assert_receive {:published, _path, %BB.Message{payload: %ServoStatus{} = status}}
      assert_in_delta status.temperature, 318.15, 1.0e-9
      assert status.voltage == 12.1
      assert status.current == 0.5

      [{3, _, _, _, _, temperature, voltage, current, _, _, _}] =
        :ets.lookup(state.servo_table, 3)

      assert {temperature, voltage, current} ==
               {status.temperature, status.voltage, status.current}
    end

    test "publishes again once the temperature moves by a kelvin", %{state: state} do
      stub_status_registers(%{
        present_position: 180.0,
        present_temperature: 45,
        present_input_voltage: 12.0,
        present_current: 0.5,
        hardware_error_status: 0
      })

      {:noreply, state} = Controller.handle_info(:tick, state)
      assert_receive {:published, _path, %BB.Message{payload: %ServoStatus{}}}

      stub_status_registers(%{
        present_position: 180.0,
        present_temperature: 46,
        present_input_voltage: 12.0,
        present_current: 0.5,
        hardware_error_status: 0
      })

      Controller.handle_info(:tick, state)

      assert_receive {:published, _path, %BB.Message{payload: %ServoStatus{} = status}}
      assert_in_delta status.temperature, 319.15, 1.0e-9
    end

    test "doesn't republish a change smaller than every deadband", %{state: state} do
      stub_status_registers(%{
        present_position: 180.0,
        present_temperature: 45,
        present_input_voltage: 12.0,
        present_current: 0.5,
        hardware_error_status: 0
      })

      {:noreply, state} = Controller.handle_info(:tick, state)
      assert_receive {:published, _path, %BB.Message{payload: %ServoStatus{}}}

      stub_status_registers(%{
        present_position: 180.0,
        present_temperature: 45.5,
        present_input_voltage: 12.05,
        present_current: 0.505,
        hardware_error_status: 0
      })

      Controller.handle_info(:tick, state)

      refute_received {:published, _path, %BB.Message{payload: %ServoStatus{}}}
    end

    test "publishes nil for a reading that fails, alongside the readings that didn't", %{
      state: state
    } do
      stub_status_registers(%{
        present_position: 180.0,
        present_temperature: {:error, :timeout},
        present_input_voltage: 12.0,
        present_current: 0.5,
        hardware_error_status: 0
      })

      Controller.handle_info(:tick, state)

      assert_receive {:published, _path, %BB.Message{payload: %ServoStatus{} = status}}
      assert status.temperature == nil
      assert status.voltage == 12.0
      assert status.current == 0.5
    end

    test "publishes nil as soon as a good reading starts failing", %{state: state} do
      stub_status_registers(%{
        present_position: 180.0,
        present_temperature: 45,
        present_input_voltage: 12.0,
        present_current: 0.5,
        hardware_error_status: 0
      })

      {:noreply, state} = Controller.handle_info(:tick, state)
      assert_receive {:published, _path, %BB.Message{payload: %ServoStatus{}}}

      stub_status_registers(%{
        present_position: 180.0,
        present_temperature: 45,
        present_input_voltage: {:error, :timeout},
        present_current: 0.5,
        hardware_error_status: 0
      })

      Controller.handle_info(:tick, state)

      assert_receive {:published, _path, %BB.Message{payload: %ServoStatus{} = status}}
      assert status.voltage == nil
    end

    test "doesn't republish a reading that keeps failing", %{state: state} do
      stub_status_registers(%{
        present_position: 180.0,
        present_temperature: 45,
        present_input_voltage: 12.0,
        present_current: {:error, :timeout},
        hardware_error_status: 0
      })

      {:noreply, state} = Controller.handle_info(:tick, state)
      assert_receive {:published, _path, %BB.Message{payload: %ServoStatus{current: nil}}}

      Controller.handle_info(:tick, state)

      refute_received {:published, _path, %BB.Message{payload: %ServoStatus{}}}
    end

    test "republishes as soon as a failing reading recovers", %{state: state} do
      stub_status_registers(%{
        present_position: 180.0,
        present_temperature: 45,
        present_input_voltage: 12.0,
        present_current: {:error, :timeout},
        hardware_error_status: 0
      })

      {:noreply, state} = Controller.handle_info(:tick, state)
      assert_receive {:published, _path, %BB.Message{payload: %ServoStatus{current: nil}}}

      stub_status_registers(%{
        present_position: 180.0,
        present_temperature: 45,
        present_input_voltage: 12.0,
        present_current: 0.5,
        hardware_error_status: 0
      })

      Controller.handle_info(:tick, state)

      assert_receive {:published, _path, %BB.Message{payload: %ServoStatus{current: 0.5}}}
    end
  end

  describe "disarm/1 with the controller running" do
    test "asks the controller to disable torque, and opens nothing itself" do
      expect(BB.Process, :call, fn TestRobot, @controller_name, :disable_all_torque, timeout ->
        assert is_integer(timeout)
        :ok
      end)

      reject(&Robotis.start_link/1)

      assert :ok = Controller.disarm(disarm_opts())
    end

    test "passes on the controller's failure, without opening the port it holds" do
      failure = %DisarmFailed{component_path: [@controller_name], reason: :no_servos_registered}

      expect(BB.Process, :call, fn TestRobot, @controller_name, :disable_all_torque, _timeout ->
        {:error, failure}
      end)

      reject(&Robotis.start_link/1)

      assert {:error, ^failure} = Controller.disarm(disarm_opts())
    end

    test "returns :ok with the :hold action without touching the bus" do
      reject(&BB.Process.call/4)
      reject(&Robotis.start_link/1)

      assert :ok = Controller.disarm(disarm_opts(disarm_action: :hold))
    end
  end

  describe "disarm/1 with the controller gone" do
    @describetag :capture_log

    test "disables torque on every registered servo over a connection of its own" do
      robot = start_robot_without_controller(__MODULE__.TopologyFailed)
      bus = start_fake_bus()
      bus_ref = Process.monitor(bus)

      expect_bus_opened(bus)
      record_torque_writes(bus)

      assert :ok = Controller.disarm(disarm_opts(robot: robot))

      assert_receive {:bus_opened, bus_opts}
      assert bus_opts[:uart_port] == @port
      assert bus_opts[:baud] == 57_600
      assert bus_opts[:control_table] == Robotis.ControlTable.XL330

      assert_torque_disabled([1, 2, 3])
      assert_receive {:DOWN, ^bus_ref, :process, ^bus, :shutdown}
    end

    test "disables torque when the robot's registry has gone with it" do
      bus = start_fake_bus()

      expect_bus_opened(bus)
      record_torque_writes(bus)

      assert :ok = Controller.disarm(disarm_opts(robot: __MODULE__.RootDown))

      assert_torque_disabled([1, 2, 3])
    end

    test "disables torque when the controller doesn't answer in time" do
      bus = start_fake_bus()

      expect(BB.Process, :call, fn TestRobot, @controller_name, :disable_all_torque, timeout ->
        exit({:timeout, {GenServer, :call, [@controller_name, :disable_all_torque, timeout]}})
      end)

      expect_bus_opened(bus)
      record_torque_writes(bus)

      assert :ok = Controller.disarm(disarm_opts())

      assert_torque_disabled([1, 2, 3])
    end

    test "keeps going past a servo that doesn't acknowledge, and reports it" do
      robot = start_robot_without_controller(__MODULE__.UnresponsiveServo)
      bus = start_fake_bus()

      expect_bus_opened(bus)
      record_torque_writes(bus, [2])

      assert {:error, %DisarmFailed{component_path: [@controller_name], failures: [failure]}} =
               Controller.disarm(disarm_opts(robot: robot))

      assert %BusError{bus: @port, address: 2, operation: :disable_torque, reason: :no_response} =
               failure

      assert_torque_disabled([1, 2, 3])
    end

    test "broadcasts torque off, but reports that it knows of no servos" do
      robot = start_robot_without_controller(__MODULE__.NoServos)
      bus = start_fake_bus()

      expect_bus_opened(bus)
      record_torque_writes(bus)

      assert {:error, %DisarmFailed{reason: :no_servos_registered}} =
               Controller.disarm(disarm_opts(robot: robot, servo_ids: []))

      assert_receive {:torque_off, 0xFE, false}
    end

    test "retries a port its previous owner is still releasing" do
      robot = start_robot_without_controller(__MODULE__.PortReleasing)
      bus = start_fake_bus()

      Robotis
      |> expect(:start_link, fn _opts -> {:error, {{:badmatch, {:error, :eagain}}, []}} end)
      |> expect(:start_link, fn _opts -> {:ok, bus} end)

      record_torque_writes(bus)

      assert :ok = Controller.disarm(disarm_opts(robot: robot))

      assert_torque_disabled([1, 2, 3])
    end

    # The real `Robotis.start_link/1`: its `init/1` crashes on a port that won't
    # open, and a link to whoever started it carries that crash with it.
    test "reports a port that won't open, and survives the bus process crashing" do
      robot = start_robot_without_controller(__MODULE__.PortMissing)
      port = "/dev/bb_servo_robotis_test_no_such_port"
      reject(&Robotis.write/5)

      assert {:error, %Disconnected{device: ^port}} =
               Controller.disarm(disarm_opts(robot: robot, port: port))
    end
  end

  describe "terminate/2" do
    test "stops the bus process so its serial port is released, without being taken down" do
      {:ok, bus} = Agent.start_link(fn -> nil end)
      bus_ref = Process.monitor(bus)

      stub(Robotis, :start_link, fn _opts -> {:ok, bus} end)
      stub(BB.Safety, :register, fn _module, _opts -> :ok end)
      stub(BB, :subscribe, fn _robot, _path -> :ok end)

      state = init_controller()

      assert :ok = Controller.terminate(:boom, state)

      # `:normal` would leave the UART process `Robotis` links to running, and
      # holding the port's lock.
      assert_receive {:DOWN, ^bus_ref, :process, ^bus, :shutdown}
    end
  end

  describe "hardware error reporting" do
    test "reports error to safety system when hardware error detected" do
      test_pid = self()

      stub(Robotis, :start_link, fn _opts -> {:ok, self()} end)
      stub(BB.Safety, :register, fn _module, _opts -> :ok end)
      stub(BB, :subscribe, fn _robot, _path -> :ok end)

      expect(BB.Safety, :report_error, fn robot, path, error ->
        send(test_pid, {:error_reported, robot, path, error})
        :ok
      end)

      state = init_controller()

      {:reply, {:ok, _table}, state} =
        Controller.handle_call({:register_servo, 1, [:joint1, :servo], 2}, self(), state)

      alias BB.Error.Protocol.Robotis.HardwareAlert

      status = %{temperature: 45.0, voltage: 12.0, current: 0.5, hardware_error: 0x04}

      new_last_status =
        Enum.reduce([1], state.last_status, fn servo_id, acc ->
          last = Map.get(acc, servo_id)

          if is_nil(last) or status.hardware_error != Map.get(last, :hardware_error) do
            path = state.bb.path ++ [:servo, servo_id]
            alert = HardwareAlert.from_bits(servo_id, status.hardware_error)
            BB.Safety.report_error(state.bb.robot, path, alert)
            Map.put(acc, servo_id, status)
          else
            acc
          end
        end)

      assert new_last_status[1] == status

      assert_receive {:error_reported, TestRobot, [:test_dynamixel, :servo, 1],
                      %HardwareAlert{servo_id: 1, alerts: [:overheating], raw_value: 0x04}}
    end
  end
end
