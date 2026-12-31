# Netivex-lib C API reference

This reference describes the public interface declared in `include/netivex.h` as of 31 December 2026. Internal protocol, serialization and transport functions are intentionally not part of this public API.

Include the header in C or C++ applications:

```c
#include "netivex.h"
```

## 1. Conventions and lifecycle

- The robot handle is an opaque `nv_dobot_t *`. Create it through `nv_dobot_open()`, not by allocating the structure yourself.
- Unless otherwise stated, an `int` return value of `0` means success; `-1` means failure and sets `errno`. Do not interpret `errno` after a successful call.
- Functions that return data use output pointers; provide valid storage and use the result only after success.
- Cartesian coordinates are expressed in millimetres, and rotational or joint-angle values in degrees.
- Timeouts are positive integers in milliseconds. The default individual communication transaction timeout is 2000 ms.
- The connection requires one exclusive owner. Concurrent calls on the same handle are not supported.
- A failed communication transaction or invalid decoded response can invalidate the connection. Further exchanges are rejected; inspect the physical state before closing, reconnecting and explicitly preparing a new operation.
- Successful command acknowledgements and reported positions do not independently prove mechanical motion or safety.

### Device connection

| Function | Parameters | Description |
| --- | --- | --- |
| `nv_dobot_open(robot, device)` | `nv_dobot_t **robot`, `const char *device` | Opens and configures the serial device. Initialize the caller's handle to `NULL` before calling. Rejects an already non-NULL handle. Does not home the robot or clear its queue. |
| `nv_dobot_close(robot)` | `nv_dobot_t **robot` | Closes the connection, frees the handle and sets it to `NULL`. Closing an already NULL handle succeeds. Does not stop motion or switch off the end effector. |

```c
nv_dobot_t *robot = NULL;

if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
    perror("Open robot");
    return 1;
}

/* Use the connected robot. */

if (nv_dobot_close(&robot) < 0) {
    perror("Close robot");
    return 1;
}
```

A handle is not a magic wand: do not wave it at two threads at the same time.

## 2. Public data types

| Type | Fields | Meaning |
| --- | --- | --- |
| `nv_dobot_t` | Opaque | Native robot connection and internal state. |
| `nv_pose_t` | `x, y, z, r; j1, j2, j3, j4` (float) | Reported Cartesian pose and four joint angles. |
| `nv_ptp_target_t` | `x, y, z, r` (float) | Absolute Cartesian target; XYZ in mm, R in degrees. |
| `nv_ptp_delta_t` | `dx, dy, dz, dr` (float) | Relative Cartesian displacement and rotation. |
| `nv_ptp_common_params_t` | `velocity_percent, acceleration_percent` (float) | PTP common velocity and acceleration percentages. |
| `nv_ptp_joint_params_t` | `velocity[4], acceleration[4]` (float arrays) | Per-joint PTP velocity and acceleration values in device protocol units. |
| `nv_ptp_coordinate_params_t` | `xyz_velocity, r_velocity, xyz_acceleration, r_acceleration` (float) | Cartesian and rotational PTP velocity and acceleration values in device protocol units. |
| `nv_ptp_jump_params_t` | `jump_height_mm, z_limit_mm` (float) | JUMP height and Z-limit parameters in millimetres. |
| `nv_alarms_t` | `bits[16]` (uint8_t) | Alarm bit mask containing 128 bits. |
| `nv_suction_state_t` | `enabled, sucking` (uint8_t) | Reported or requested suction control flags (0 or 1). |
| `nv_io_mode_t` | Enumeration | Pin multiplexing mode (see I/O section). |

`NV_ALARM_BYTES` is 16; `NV_ALARM_COUNT` is 128.

## 3. Telemetry and alarms

| Function | Parameters | Description |
| --- | --- | --- |
| `nv_dobot_get_pose(robot, pose)` | Handle; `nv_pose_t *pose` | Reads XYZ/R and J1–J4. The pose is robot telemetry, not an external metrology result. |
| `nv_dobot_get_alarms(robot, alarms)` | Handle; `nv_alarms_t *alarms` | Reads the complete alarm bit mask. |
| `nv_alarms_is_active(alarms, alarm_id)` | `const nv_alarms_t *alarms`; `unsigned int alarm_id` | Checks one alarm bit (ID 0–127). Returns **1** if active, **0** if inactive, **-1** on error. Does not communicate with the robot. |
| `nv_dobot_clear_alarms(robot)` | Handle | Explicitly requests alarm clearing. Does not resolve the underlying fault or restart the queue. |

Example: read the active alarm IDs.

```c
nv_alarms_t alarms;

if (nv_dobot_get_alarms(robot, &alarms) == 0) {
    for (unsigned int i = 0; i < NV_ALARM_COUNT; ++i) {
        if (nv_alarms_is_active(&alarms, i) == 1) {
            printf("Active alarm: %u (0x%02X)\n", i, i);
        }
    }
}
```

Always diagnose the cause of an alarm before clearing it. The library deliberately does not clear alarms automatically.

## 4. Low-level queue management

The low-level interface allows the caller to enqueue and execute their own command sequences. Queue operations affect the robot's queue directly, and can invalidate the high-level motion-ready state.

| Function | Parameters | Description |
| --- | --- | --- |
| `nv_dobot_queue_get_index(robot, index)` | Handle; `uint64_t *index` | Reads the device-reported current queue index. It does not retrieve the queue contents or length. |
| `nv_dobot_queue_start(robot)` | Handle | Requests execution of the queue, including any previously pending commands. |
| `nv_dobot_queue_stop(robot)` | Handle | Requests stopping queue execution. An acknowledgement is not proof of an instantaneous physical stop. |
| `nv_dobot_queue_force_stop(robot)` | Handle | Sends the device's force-stop queue command. It is not a safety-rated emergency stop. |
| `nv_dobot_queue_clear(robot)` | Handle | Explicitly requests clearing pending queue commands. |
| `nv_dobot_queue_wait(robot, target_index, timeout_ms)` | Handle; `uint64_t target_index`; `int timeout_ms` | Polls the current index and alarms until the target is reached. Rejects an observed index above the target or a regression between observations (`EPROTO`), and aborts on an alarm or timeout. Does not start or stop the queue itself. |

### Enqueued motions

Every enqueue function reports a device-assigned queue index via `uint64_t *index`. Enqueuing is not the same as confirming completion.

| Function | Additional parameters | Description |
| --- | --- | --- |
| `nv_dobot_home_enqueue(robot, index)` | Index output | Enqueues HOME. |
| `nv_dobot_movj_enqueue(robot, target, index)` | `const nv_ptp_target_t *target`, index output | Enqueues absolute MOVJ (joint-interpolated motion to a Cartesian target). |
| `nv_dobot_movl_enqueue(robot, target, index)` | Target, index output | Enqueues absolute MOVL (linear motion mode). |
| `nv_dobot_jump_enqueue(robot, target, index)` | Target, index output | Enqueues absolute JUMP, using the configured JUMP parameters. |
| `nv_dobot_movl_relative_enqueue(robot, delta, index)` | `const nv_ptp_delta_t *delta`, index output | Enqueues relative MOVL. |

The caller must deliberately control queue contents, execution, timeout handling and completion verification. Do not mix externally managed queue execution with high-level motion without explicitly re-establishing the high-level prepared state.

The next index is not a promise that the universe will cooperate.

## 5. High-level blocking motion API

Use this API when individual blocking moves are more convenient than manually managing queue transactions.

| Function | Additional parameters | Description |
| --- | --- | --- |
| `nv_dobot_motion_prepare(robot, timeout_ms)` | `int timeout_ms` | Explicitly requests STOP and CLEAR under one deadline, then marks the high-level motion layer prepared. **Discards pending commands.** |
| `nv_dobot_home(robot, timeout_ms)` | Timeout | Executes HOME and waits for the associated queue index. |
| `nv_dobot_movj(robot, target, timeout_ms)` | `const nv_ptp_target_t *target`, timeout | Executes absolute MOVJ. |
| `nv_dobot_movl(robot, target, timeout_ms)` | Target, timeout | Executes absolute MOVL. |
| `nv_dobot_jump(robot, target, timeout_ms)` | Target, timeout | Executes absolute JUMP. The complete configured jump trajectory must be reachable. |
| `nv_dobot_movl_relative(robot, delta, timeout_ms)` | `const nv_ptp_delta_t *delta`, timeout | Executes relative MOVL. |

### High-level motion contract

1. Confirm the robot is stationary, the work area is clear, and no other application owns the connection.
2. Explicitly prepare the motion layer. Preparation stops queue execution and clears pending commands; doing so changes device state.
3. For each blocking motion, Netivex checks alarms, obtains the initial index, enqueues the command, validates its returned index, starts the queue, waits for completion, requests STOP and checks alarms again.
4. The normal sequence uses one absolute operation deadline. A separate best-effort STOP following a failure may extend the overall return time.
5. On successful completion the motion layer remains prepared for the next high-level move. A failed sequence, raw queue manipulation, or communication failure invalidates its readiness.
6. A valid motion call on an unprepared connection fails with `EPERM`. Subsequent exchanges on an invalid communication state fail with `EIO`.
7. Success confirms the expected queue index and the successful software checks, not independent position accuracy, a collision-free trajectory, or safety-rated stopping.

After a failure, do not automatically restart the queue. Inspect the physical robot, obtain diagnostics when communication permits, resolve the fault and prepare a new operation explicitly.

### Example (illustrative fragment)

Assume the robot is connected, stationary, and `verified_target` is a validated reachable `nv_ptp_target_t`. The user has approved clearing the queue.

```c
if (nv_dobot_motion_prepare(robot, 5000) < 0) {
    perror("Prepare motion");
    /* Cancel operation and inspect robot state. */
    return 1;
}

if (nv_dobot_movl(robot, &verified_target, 60000) < 0) {
    perror("MOVL");
    /* Do not automatically restart the queue. */
    return 1;
}

/* Read pose and verify the actual target separately if required. */
```

## 6. PTP configuration

The following functions read or set parameters independently of executing motion. Setters do not enqueue a move.

| Function | Parameters after robot | Description |
| --- | --- | --- |
| `nv_dobot_ptp_get_common_params(robot, params)` | `nv_ptp_common_params_t *params` | Reads common velocity and acceleration percentages. |
| `nv_dobot_ptp_set_common_params(robot, params)` | `const nv_ptp_common_params_t *params` | Sets common percentages. Both must be finite and in the range 1–100 inclusive. |
| `nv_dobot_ptp_get_joint_params(robot, params)` | `nv_ptp_joint_params_t *params` | Reads per-joint PTP velocities and accelerations. |
| `nv_dobot_ptp_set_joint_params(robot, params)` | `const nv_ptp_joint_params_t *params` | Sets per-joint values. Each value must be finite and strictly positive. |
| `nv_dobot_ptp_get_coordinate_params(robot, params)` | `nv_ptp_coordinate_params_t *params` | Reads Cartesian and rotational PTP velocity and acceleration parameters. |
| `nv_dobot_ptp_set_coordinate_params(robot, params)` | `const nv_ptp_coordinate_params_t *params` | Sets coordinate parameters. Each value must be finite and strictly positive. |
| `nv_dobot_ptp_get_jump_params(robot, params)` | `nv_ptp_jump_params_t *params` | Reads JUMP height and Z-limit settings. |
| `nv_dobot_ptp_set_jump_params(robot, params)` | `const nv_ptp_jump_params_t *params` | Sets JUMP parameters. Values must be finite, and the jump height must be non-negative. |

The validation above describes the checks performed by the library; it does not establish a safe operating range for every robot pose or firmware version. Use the robot's appropriate configuration and verify the resulting values by reading the parameters back.

JUMP is not just MOVL with more enthusiasm: its complete trajectory matters.

## 7. I/O multiplexing, digital output and ADC

### Pin modes

| Constant | Value | Meaning |
| --- | ---: | --- |
| `NV_IO_MODE_DUMMY` | 0 | Dummy/unassigned mode |
| `NV_IO_MODE_DO` | 1 | Digital output |
| `NV_IO_MODE_PWM` | 2 | PWM mode |
| `NV_IO_MODE_DI` | 3 | Digital input mode |
| `NV_IO_MODE_ADC` | 4 | Analog input mode |

The numeric DO and PWM values match the project's implemented and experimentally investigated protocol mapping. Not all physical pins support all modes. Digital input reading and PWM duty-cycle control are not currently exposed as implemented public functions.

### Low-level API

| Function | Additional parameters | Description |
| --- | --- | --- |
| `nv_dobot_io_set_mode(robot, address, mode)` | `unsigned int address`, `nv_io_mode_t mode` | Explicitly configures the pin multiplexer. |
| `nv_dobot_digital_output_set(robot, address, level)` | Address, `unsigned int level` | Writes LOW (0) or HIGH (1) to a digital output. |
| `nv_dobot_io_get_adc(robot, address, value)` | Address, `uint16_t *value` | Reads an unsigned raw ADC value (0–4095). Invalid response addresses and out-of-range values are treated as protocol errors. |

### High-level convenience API

| Function | Additional parameters | Description |
| --- | --- | --- |
| `nv_dobot_pin_mode(robot, pin, mode)` | `unsigned int pin`, `nv_io_mode_t mode` | Convenience wrapper around `nv_dobot_io_set_mode()`. |
| `nv_dobot_digital_write(robot, pin, value)` | Pin, `unsigned int value` | Convenience wrapper around `nv_dobot_digital_output_set()`. |
| `nv_dobot_analog_read(robot, pin, value)` | Pin, `uint16_t *value` | Convenience wrapper around `nv_dobot_io_get_adc()`. |

The library accepts numerical pin addresses 1–20, but this is not a statement of their individual electrical capabilities. Configure the required mode explicitly; a read or write does not implicitly change it.

The ADC value is raw, not a calibrated voltage. Verify voltage limits, reference voltage, wiring and load compatibility before applying any signal. Previous testing used an externally measured digital output and a verified resistor-divider loopback.

## 8. Suction

| Function | Additional parameters | Description |
| --- | --- | --- |
| `nv_dobot_suction_get(robot, state)` | `nv_suction_state_t *state` | Reads the reported enable and sucking flags. |
| `nv_dobot_suction_set(robot, state)` | `const nv_suction_state_t *state` | Sets the two flags. Each must be 0 or 1; enabled=0 with sucking=1 is rejected. |
| `nv_dobot_suction_on(robot)` | None | Sets enabled=1, sucking=1. |
| `nv_dobot_suction_off(robot)` | None | Sets enabled=1, sucking=0. |
| `nv_dobot_suction_disable(robot)` | None | Sets enabled=0, sucking=0. |

These functions control the end effector and do not initiate an arm motion. They do not measure vacuum, grip quality or payload security. Verify the physical load before switching suction off or disabling it.

## 9. Error handling

| Typical errno | Meaning |
| --- | --- |
| `EINVAL` | Invalid pointer, argument, mode, parameter or timeout. |
| `EBUSY` | Attempt to open an already initialized handle, or a busy resource. |
| `EPERM` | High-level motion layer not prepared. |
| `EIO` | Communication is invalid or an I/O failure has occurred. |
| `ECANCELED` | Motion or queue wait canceled because an active alarm was detected. |
| `EPROTO` | Invalid response or unexpected queue-index progression. |
| `ETIMEDOUT` | Communication or operation deadline expired. |

Other system errors can be propagated from the serial transport. Do not assume the table is exhaustive.

Check return values. On failure, preserve diagnostic information before attempting recovery. A failed command may have reached the robot even if its reply was not received. Avoid blind command retries.

The library cannot guarantee a successful stop after communication loss. Use independent physical safety measures, and never rely on queue STOP or FORCE STOP as a safety-rated emergency stop.

## 10. Building and examples

See the [repository README](../README.md) for building and the `examples/` directory for runnable C programs. `tests/` contains automated protocol, transport, queue, motion and I/O test cases.

For the convenient Python interface, see the [Python API reference](PYTHON_API.md).
