# Wire protocol

Little-endian, packed, over USB-CDC or UART (921600 baud, 8N1; baud is ignored on native USB).

    frame = 0xAA 0x55 | payload | CRC8(payload)        CRC-8, polynomial 0x07, init 0x00

The PC sends one `SensorPkt` per control tick and the ESP32 answers with exactly one `ActuatorPkt`
carrying the same `seq`. The PC discards stale replies and, on timeout (100 ms), holds the last command.

## PC → ESP32: `SensorPkt` (51 B payload, 54 B frame)
| Field | Type | Unit | Notes |
|---|---|---|---|
| seq | u16 | | incremented each tick |
| flags | u8 | | bit0 = RESET: clear filters/integrators |
| dt | f32 | s | control period (0.004) |
| gyro[3] | f32 | rad/s | body frame x,y,z (y = pitch rate, z = yaw rate) |
| accel[3] | f32 | m/s² | body frame, includes gravity (+z ≈ 9.81 at rest) |
| wheel_vel[2] | f32 | rad/s | left, right, relative to the shank |
| cmd_v | f32 | m/s | forward speed command |
| cmd_w | f32 | rad/s | yaw rate command |
| cmd_h | f32 | m | hip-to-axle leg height command |

## ESP32 → PC: `ActuatorPkt` (33 B payload, 36 B frame)
| Field | Type | Unit | Notes |
|---|---|---|---|
| seq | u16 | | echo |
| flags | u8 | | bit0 = FALLEN |
| wheel_tau[2] | f32 | N·m | left, right |
| hip | f32 | rad | position target, both legs |
| knee | f32 | rad | position target, both legs |
| dbg_pitch | f32 | rad | brain's pitch estimate |
| dbg_v | f32 | m/s | brain's speed estimate |
| dbg_pitch_ref | f32 | rad | lean angle requested by the speed loop |
| compute_us | u16 | µs | time spent in the control step |

The authoritative definitions are `firmware/esp32_brain/protocol.h` and the `*_FMT` strings in
`sim/esp32_hil.py`; `tests/test_hil.py` checks they agree.
