# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.Robotis.ActuatorRefusalTest do
  @moduledoc """
  Runs the actuator under `BB.Actuator.Server` in a real robot, to check that a
  failed bus write reaches the caller as a refusal and leaves the actuator
  running. `BB.Servo.Robotis.ActuatorTest` covers the callbacks on their own.
  """
  use ExUnit.Case, async: true

  @moduletag :capture_log

  alias BB.Error.Hardware.BusError

  @port "/dev/ttyUSB0"

  # Answers the calls the actuator makes, keeping the servo's ETS row the way
  # the real controller does, and fails whichever request it has been told to
  # with the error it was given — the real controller builds the `BusError`.
  defmodule FakeController do
    @moduledoc false
    use BB.Controller, options_schema: []

    @impl BB.Controller
    def disarm(_opts), do: :ok

    @impl BB.Controller
    def init(opts) do
      bb = Keyword.fetch!(opts, :bb)
      BB.Safety.register(__MODULE__, robot: bb.robot, path: bb.path)
      {:ok, %{table: :ets.new(:fake_servo_table, [:set, :public]), failures: %{}}}
    end

    @impl BB.Controller
    def handle_call({:fail, request, reason}, _from, state),
      do: {:reply, :ok, put_in(state.failures[request], reason)}

    def handle_call(request, _from, state) when is_map_key(state.failures, request),
      do: {:reply, {:error, state.failures[request]}, state}

    def handle_call(request, _from, state), do: {:reply, answer(request, state.table), state}

    defp answer(:get_control_table, _table), do: {:ok, Robotis.ControlTable.XM430}
    defp answer({:read, _id, :model_number}, _table), do: {:ok, 1020}
    defp answer({:read, _id, :operating_mode}, _table), do: {:ok, :position_control}
    defp answer({:write_raw, _id, :profile_velocity, _raw}, _table), do: :ok

    defp answer({:write, id, :torque_enable, enabled?}, table) do
      :ets.update_element(table, id, [{11, enabled?}])
      :ok
    end

    defp answer({:register_servo, id, path, _deadband}, table) do
      :ets.insert(table, {id, path, 2, nil, nil, nil, nil, nil, nil, nil, false})
      {:ok, table}
    end

    defp answer({:resume_servo, id, _pending_write}, table) do
      :ets.update_element(table, id, [{10, nil}, {11, true}])
      :ok
    end
  end

  defmodule Robot do
    @moduledoc false
    use BB

    controllers do
      controller(:dynamixel, BB.Servo.Robotis.ActuatorRefusalTest.FakeController)
    end

    topology do
      link :base do
        joint :shoulder do
          type(:revolute)

          limit do
            lower(~u(-90 degree))
            upper(~u(90 degree))
            effort(~u(1 newton_meter))
            velocity(~u(60 degree_per_second))
          end

          actuator(:servo, {BB.Servo.Robotis.Actuator, servo_id: 1, controller: :dynamixel})

          link(:arm)
        end
      end
    end
  end

  setup do
    start_supervised!(Robot)
    :ok = BB.Safety.arm(Robot)

    actuator = BB.Process.whereis(Robot, :servo)
    %{actuator: actuator, monitor: Process.monitor(actuator)}
  end

  defp fail(request, operation) do
    error = %BusError{bus: @port, address: 1, operation: operation, reason: :no_response}
    :ok = BB.Process.call(Robot, :dynamixel, {:fail, request, error})
  end

  # A synchronous call through the actuator proves it has finished with the
  # command, so an absent `:DOWN` means it didn't crash rather than not yet.
  defp assert_still_running(%{actuator: actuator, monitor: monitor}) do
    :sys.get_state(actuator)
    refute_received {:DOWN, ^monitor, :process, ^actuator, _reason}
  end

  describe "a Stop whose torque cut fails" do
    setup do
      :ok = BB.Actuator.set_position(Robot, :servo, 0.0)
      fail({:write, 1, :torque_enable, false}, :disable_torque)
    end

    test "is refused to a :pubsub caller", context do
      assert {:error,
              %BusError{
                bus: @port,
                address: 1,
                operation: :disable_torque,
                reason: :no_response
              }} = BB.Actuator.stop(Robot, :servo, delivery: :pubsub)

      assert_still_running(context)
    end

    test "is refused to a :direct caller that asked", context do
      command_id = make_ref()

      :ok =
        BB.Actuator.stop(Robot, :servo,
          delivery: :direct,
          command_id: command_id,
          reply_on_reject?: true
        )

      assert_receive {:bb, :command_rejected, :servo, ^command_id,
                      %BusError{operation: :disable_torque, reason: :no_response}}

      assert_still_running(context)
    end
  end

  describe "a passive servo whose resume fails" do
    test "refuses a Position", context do
      fail({:resume_servo, 1, {:goal_position, 2048}}, :resume_servo)

      assert {:error, %BusError{operation: :resume_servo, reason: :no_response}} =
               BB.Actuator.set_position(Robot, :servo, 0.0)

      assert_still_running(context)
    end

    test "refuses a Hold", context do
      fail({:resume_servo, 1, :present_position}, :resume_servo)

      assert {:error, %BusError{operation: :resume_servo, reason: :no_response}} =
               BB.Actuator.hold(Robot, :servo, delivery: :pubsub)

      assert_still_running(context)
    end
  end
end
