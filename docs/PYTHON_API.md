# Netivex-lib Python API reference

The Python package exposes an object-oriented interface to the Netivex native C library through `ctypes`. It uses the same communication protocol, queue logic and error handling as the C API.

No second implementation of the protocol. No mysterious byte-by-byte ritual in Python. Just a little native-library magic with a very mundane explanation.

This reference describes the implemented Python interface as of 31 December 2026. For low-level C commands not yet exposed in Python, see the [C API reference](C_API.md).

## 1. Building and importing

First build the native shared library:

```bash
cmake -S . -B build
cmake --build build -j"$(nproc)"
```

From the repository root, run Python using the source package:

```bash
PYTHONPATH=python python3
```

```python
from netivex import Dobot, PinMode, Pose, SuctionState, PTPCommonParams
```

The default native-library path in the source checkout is `build/libnetivex.so`. It can be overridden with the `NETIVEX_LIBRARY` environment variable or with the explicit `library_path` constructor argument. No package installation through pip is required or provided in this development version.

The shared library must match the host architecture. An x86-64 shared library cannot be reused as an ARM64 binary; build it for the target system.

## 2. Connecting and disconnecting

### `Dobot(device="/dev/ttyUSB0", library_path=None)`

Creates a connection to the specified serial device.

| Parameter | Description |
| --- | --- |
| `device` | Serial-device path, for example `/dev/ttyUSB0`. |
| `library_path` | Optional path to the native shared library. Overrides the default location/environment setting. |

Raises `OSError` if opening the native library or robot connection fails. Construction does not automatically home the robot, clear its queue or start motion.

### `close()`

Closes the connection and releases the native handle. Calling it again after successful closure is allowed. It does not guarantee that motion has stopped or the end effector has been switched off.

The context manager automatically closes the connection:

```python
with Dobot("/dev/ttyUSB0") as robot:
    print(robot.get_pose())
```

Use a single owner of the serial connection. Concurrent use of the same `Dobot` instance from multiple threads is not supported.

## 3. Returned data types

The package exports immutable data classes for telemetry and settings.

| Class | Fields | Meaning |
| --- | --- | --- |
| `Pose` | `x, y, z, r, j1, j2, j3, j4` | Reported Cartesian coordinates in mm, rotation and joint angles in degrees. |
| `SuctionState` | `enabled, sucking` | Boolean values representing the reported suction flags. |
| `PTPCommonParams` | `velocity_percent, acceleration_percent` | Common PTP motion percentages. |

`PinMode` is an integer enumeration (see I/O).

## 4. Telemetry and diagnostics

| Method | Returns | Description |
| --- | --- | --- |
| `get_pose()` | `Pose` | Reads Cartesian position, rotation and joint angles. |
| `get_queue_index()` | `int` | Reads the device-reported current queue index (native unsigned 64-bit value). Does not expose the internal queue contents. |
| `get_alarms()` | `tuple[int, ...]` | Returns active alarm IDs. An empty tuple means no alarms were reported. |
| `clear_alarms()` | `None` | Explicitly requests alarm clearing. Does not resolve the underlying fault or start the queue. |

Example:

```python
with Dobot("/dev/ttyUSB0") as robot:
    pose = robot.get_pose()
    print(f"X={pose.x:.3f}, Y={pose.y:.3f}, Z={pose.z:.3f}")
    print("Queue index:", robot.get_queue_index())
    print("Alarms:", robot.get_alarms())
```

## 5. High-level motion API

All motion methods are blocking. They require a prepared motion layer, a valid connection, and a physically verified reachable trajectory.

| Method | Parameters | Description |
| --- | --- | --- |
| `prepare_motion(timeout_ms=5000)` | Positive timeout in ms | Requests STOP and CLEAR, then prepares high-level motion. **Discards pending queue commands.** |
| `home(timeout_ms=60000)` | Timeout | Runs HOME and waits for completion of its queue index. |
| `movj(x, y, z, r, timeout_ms=60000)` | Absolute Cartesian target and timeout | Executes MOVJ. XYZ in mm and R in degrees. |
| `movl(x, y, z, r, timeout_ms=60000)` | Absolute target and timeout | Executes MOVL. |
| `jump(x, y, z, r, timeout_ms=60000)` | Absolute target and timeout | Executes JUMP using existing device jump parameters. Verify the entire jump path. |
| `movl_relative(dx, dy, dz, dr, timeout_ms=60000)` | Relative displacement, rotation and timeout | Executes relative MOVL. |

All these methods return `None` on success; native failures raise `OSError`. Coordinates are converted to finite IEEE 754 single-precision C values. Timeout arguments must be positive integers within the native C integer range.

### Motion example (illustrative fragment)

For a connected, stationary robot: validate the target and complete motion path, confirm that pending commands may be cleared, and then invoke the methods explicitly. `verified_target` in this fragment is a caller-provided tuple of reachable X/Y/Z/R coordinates, not a predefined safe position.

```python
robot.prepare_motion()
robot.movl(*verified_target, timeout_ms=60000)
print(robot.get_pose())
```

The preparation and movement calls are intentionally separate. The library does not automatically clear pending commands to make an attempted move succeed.

After a successful move, the layer remains prepared for another high-level move. A failed motion sequence or queue interference invalidates the prepared state. A subsequent valid motion call can raise `OSError` with `errno.EPERM`.

Motion success depends on queue-index completion and software checks. It does not independently verify mechanical accuracy or guarantee a collision-free path. Read and verify the resulting pose if the application requires it.

An operation timeout is shared across the normal motion sequence. A separate best-effort stop after failure can extend the overall time before the method returns.

## 6. I/O

### `PinMode`

| Member | Native value |
| --- | ---: |
| `PinMode.DUMMY` | 0 |
| `PinMode.DO` | 1 |
| `PinMode.PWM` | 2 |
| `PinMode.DI` | 3 |
| `PinMode.ADC` | 4 |

### Methods

| Method | Returns | Description |
| --- | --- | --- |
| `pin_mode(pin, mode)` | `None` | Explicitly configures the pin multiplexing mode. |
| `digital_write(pin, value)` | `None` | Writes LOW (0) or HIGH (1) to a configured digital output. |
| `analog_read(pin)` | `int` | Reads an ADC value between 0 and 4095. |

Pins must be integers in the range 1–20 accepted by the library. Individual pins do not necessarily support every mode. DI/PWM mode selection is exposed, but digital input reading and PWM duty control are not implemented in the current Python API.

For a verified output load and analog wiring, the interface looks like this:

```python
robot.pin_mode(13, PinMode.DO)
robot.digital_write(13, 1)
robot.digital_write(13, 0)

robot.pin_mode(15, PinMode.ADC)
raw_value = robot.analog_read(15)
```

This is an illustrative fragment for already verified connected hardware. It does not prescribe a physical connection or prove that a particular signal is within the analog input's limits. Returned ADC values are raw counts; voltage conversion requires an appropriate reference and calibration.

The pin mode is explicit because electronics, unlike fantasy magic, tends to dislike creative interpretations of voltage.

## 7. Suction

| Method | Returns | Description |
| --- | --- | --- |
| `suction_on()` | `None` | Requests enabled=1 and sucking=1. |
| `suction_off()` | `None` | Requests enabled=1 and sucking=0. |
| `suction_disable()` | `None` | Requests enabled=0 and sucking=0. |
| `get_suction_state()` | `SuctionState` | Reads the reported suction control flags. |

A true `sucking` flag is not an external vacuum measurement and does not guarantee that a payload is held securely. Verify the physical load before changing suction state.

## 8. PTP common parameters

| Method | Returns | Description |
| --- | --- | --- |
| `get_ptp_common_params()` | `PTPCommonParams` | Reads common velocity and acceleration percentages. |
| `set_ptp_common_params(velocity, acceleration)` | `None` | Requests new velocity and acceleration percentages. Each must be finite and within 1–100 as checked by the C library. |

To verify a requested setting, read the parameters back after setting them. The percentages do not define a universal safe operating speed.

Other native PTP configuration methods (joint, coordinate and JUMP parameters), low-level enqueue functions and explicit low-level queue controls are currently available through the C API, but not through the documented Python `Dobot` class.

## 9. Exceptions and recovery

| Exception | Meaning |
| --- | --- |
| `OSError` | Native operation or library-loading failure. For native API failures, inspect `exc.errno`. |
| `ValueError` | Invalid Python-level value (mode, pin, level, timeout or non-finite motion coordinate, for example). |
| `TypeError` | A parameter has an incompatible Python type. |
| `RuntimeError` | Attempt to use a closed robot connection. |
| `OverflowError` | A value may be too large to convert into a required Python/native numeric representation. |

Common native errors include `EINVAL`, `EPERM` (not prepared), `ECANCELED` (active alarm), `EPROTO` (protocol/index issue), `ETIMEDOUT` and `EIO` (invalid communication).

```python
import errno

try:
    with Dobot("/dev/ttyUSB0") as robot:
        print(robot.get_pose())
except OSError as exc:
    if exc.errno == errno.ETIMEDOUT:
        print("Communication timed out")
    else:
        print(f"Netivex error: {exc}")
```

Inspect the physical robot after a failed motion or transaction. A command may have been accepted even when its reply is lost. Do not automatically retry the operation or restart the queue.

A connection close and the Python context manager release communication resources, not mechanical energy. Neither is an emergency-stop function. Timeout and best-effort stop behaviour depend on communication availability; use independent physical safety measures.

## 10. Automated testing

From the repository root:

```bash
PYTHONPATH=python python3 -m unittest discover -s python/tests -v
```

The integration tests communicate with a simulated robot through a Linux pseudo-terminal (PTY). They exercise the real native `libnetivex.so` library and check the transmitted binary frames, reply decoding and error handling without moving a physical robot.

As of 31 December 2026, the 10 Python integration tests passed on Linux x86-64. Physical tests also verified pose/diagnostics, relative motion, suction and ADC loopback.

## 11. Physical demonstration program

The repository includes `python/examples/dobot_highlevel.py`. Start in read-only mode:

```bash
PYTHONPATH=python python3 python/examples/dobot_highlevel.py /dev/ttyUSB0 pose
```

The example also accepts `home`, `movj`, `movl`, `relative`, `jump`, `suction`, `digital` and `adc` modes. PTP demonstration moves use an explicit `--dz` of +10 or -10 mm, with a confirmation prompt. These are test options, not universally safe movements. Before a physical test, verify configuration, target reachability, the complete motion path, load and electrical wiring as applicable.

## 12. Planned Python improvements

- Installable Python package with a clear native-library distribution workflow.
- ARM64 verification on Raspberry Pi.
- Additional wrappers for low-level queues and PTP configuration.
- Extended diagnostics and telemetry utilities for the planned network-based machine vision system.

The current version intentionally retains a small, explicit API. It is easier to document ten good ideas than to debug a hundred clever ones.
