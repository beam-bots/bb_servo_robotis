# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.Robotis.Message.ServoStatus do
  @moduledoc """
  Status information for a Robotis/Dynamixel servo.

  Published periodically by the controller when status polling is enabled.
  Each servo's status is published at the same path as its joint's `JointState`,
  `[:sensor, controller_name, joint_name]`, with the joint name as its `frame_id`.
  Filter on `:message_types` to receive one and not the other:

      # One servo
      BB.subscribe(MyRobot, [:sensor, :dynamixel, :shoulder], message_types: [ServoStatus])

      # Every servo on the controller's bus
      BB.subscribe(MyRobot, [:sensor, :dynamixel], message_types: [ServoStatus])

  ## Fields

  - `servo_id` - The servo ID (1-253)
  - `temperature` - Internal temperature in kelvin, the SI unit, as BB message
    values always are. A servo reading 45 °C reports 318.15. `nil` when the read failed.
  - `voltage` - Input voltage in Volts, `nil` when the read failed
  - `current` - Present current draw in Amps, `nil` when the read failed
  - `hardware_error` - Hardware error flags, 0 when there are none, `nil` when
    the read failed

  ## Hardware Error Flags

  The `hardware_error` field contains bit flags indicating error conditions:

  - Bit 0: Input voltage error
  - Bit 2: Overheating error
  - Bit 3: Motor encoder error
  - Bit 4: Electrical shock error
  - Bit 5: Overload error

  ## Examples

      alias BB.Servo.Robotis.Message.ServoStatus

      {:ok, msg} = ServoStatus.new(:shoulder,
        servo_id: 1,
        temperature: 318.15,
        voltage: 12.1,
        current: 0.5,
        hardware_error: nil
      )
  """

  defstruct [
    :servo_id,
    :temperature,
    :voltage,
    :current,
    :hardware_error
  ]

  use BB.Message,
    schema: [
      servo_id: [type: :pos_integer, required: true, doc: "Servo ID (1-253)"],
      temperature: [
        type: {:or, [:number, {:literal, nil}]},
        required: true,
        doc: "Temperature in kelvin (nil when the read failed)"
      ],
      voltage: [
        type: {:or, [:number, {:literal, nil}]},
        required: true,
        doc: "Input voltage in Volts (nil when the read failed)"
      ],
      current: [
        type: {:or, [:number, {:literal, nil}]},
        required: true,
        doc: "Current draw in Amps (nil when the read failed)"
      ],
      hardware_error: [
        type: {:or, [:non_neg_integer, {:literal, nil}]},
        default: nil,
        doc: "Hardware error flags, 0 when there are none (nil if the read failed)"
      ]
    ]

  @type t :: %__MODULE__{
          servo_id: pos_integer(),
          temperature: number() | nil,
          voltage: number() | nil,
          current: number() | nil,
          hardware_error: non_neg_integer() | nil
        }
end
