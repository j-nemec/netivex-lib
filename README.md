<p align="center">
  <img src="docs/assets/netivex-logo.png"
       alt="Netivex"
       width="400">
</p>

# Netivex-lib

**An independent C and Python framework for robotic arm control, communication and telemetry.**

The robot does the moving. Netivex does the talking. The developer supplies the coffee.

Netivex-lib provides a modular alternative to proprietary robot-control libraries. Its first supported robot is the **Dobot Magician**. The C implementation handles binary protocol encoding, serial communication, command queues and error handling; the Python API builds on the same native library rather than reimplementing the protocol.

## Project status

**Development version — 0.2.0 (31 December 2026).**

The current implementation has been built and tested on Linux x86-64 (Kubuntu), including communication with a physical Dobot Magician. The initial ARM64 validation is the next milestone, not a completed test.

### Implemented

- Linux POSIX serial transport, exclusive port access and virtual serial terminal (PTY) support.
- Binary frame encoding/decoding, checksum validation, serialization and bounded communication transactions.
- Low-level C API for HOME, absolute and relative PTP motion, queue management, alarms, and motion parameters.
- Blocking high-level C motion API with a shared operation deadline and explicit queue preparation.
- Cartesian pose and joint-angle telemetry, queue index reporting, and alarm detection.
- Suction control, I/O multiplexing, digital output and raw analog input (ADC).
- Static and shared C libraries.
- High-level Python bindings using the standard-library `ctypes` module, including context-manager support.
- Automated C tests and Python integration tests using simulated serial devices.

### Project validation

| Test | Result |
| --- | --- |
| C automated test suites | 12/12 passed |
| Python integration tests | 10/10 passed |
| Physical C API tests | HOME, MOVJ, MOVL, relative MOVL, JUMP, suction, digital output, multiplexing and ADC verified |
| Physical Python API tests | Pose/diagnostics, relative motion, suction, digital output and ADC loopback verified |
| Real alarm handling | A JUMP planning alarm was detected and reported; a subsequent test from a different pose completed |
| Raspberry Pi ARM64 | Planned for the next milestone |

Physical motion verification used the robot's reported pose; this is not an independent measurement of mechanical accuracy. Digital output voltage was measured externally and ADC loopback was tested using a verified resistor divider.

### Raspberry Pi ARM64 validation

On December 31, 2026, Netivex-lib v0.2.0 was successfully
compiled and tested on a Raspberry Pi 4 Model B Rev 1.5
running 64-bit Raspberry Pi OS (Debian 13 Trixie).

All 12 C test suites and 10 Python integration tests passed.
Selected physical robot operations were successfully verified
without any source code modifications.

[ARM64 validation report](docs/experiments/2026-12-31/raspberry_pi_arm64.md)

## Architecture

```text
 C application                       Python application
      |                                      |
 libnetivex.a                          Python API (ctypes)
      |                                      |
      |                                libnetivex.so
      +------------------+-------------------+
                         |
               Dobot public C API
                         |
             Motion / Queue / I/O / Alarms
                         |
             Transaction / Protocol / Codec
                         |
                  POSIX serial transport
                         |
                    Dobot Magician
```

All robot communication is implemented in C. Python exposes a convenient object-oriented interface to the same functions, so the protocol has only one place to hide its surprises.

## Repository layout

```text
include/          Public C header (netivex.h)
src/core/         Protocol, serialization and transactions
src/transport/    Linux POSIX serial transport
src/dobot/        Robot commands and high-level motion
examples/         C demonstration programs
tests/            Automated C tests
python/netivex/   Python package and native bindings
python/examples/  Python demonstration programs
python/tests/     Python integration tests
docs/             API references and experiment records
reference/legacy/ Original experimental implementations
```

## Building on Linux

Requirements: a C11 compiler (GCC or Clang), CMake 3.20 or newer, a build tool, Git, and Python 3 for the Python examples and tests. The Python bindings do not require external packages.

From the repository root:

```bash
cmake -S . -B build
cmake --build build -j"$(nproc)"
```

The build produces:

- `build/libnetivex.a` — static library for C applications.
- `build/libnetivex.so` — shared library for Python and dynamically linked applications.

On Linux, CMake also produces the versioned shared-library file and its symbolic links.

### Running tests

```bash
ctest --test-dir build --output-on-failure
PYTHONPATH=python python3 -m unittest discover -s python/tests -v
```

These automated tests do not require a physical robot and must not be interpreted as physical safety testing.

## Quick start

Connect the Dobot, make sure no other application owns the serial port, and identify its device path (for example, `/dev/ttyUSB0`). Appropriate serial-device permissions are required.

### C: read the robot's pose

```c
#include <stdio.h>
#include "netivex.h"

int main(void) {
    nv_dobot_t *robot = NULL;
    nv_pose_t pose;

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("Open robot");
        return 1;
    }

    if (nv_dobot_get_pose(robot, &pose) < 0) {
        perror("Read pose");
        nv_dobot_close(&robot);
        return 1;
    }

    printf("X = %.3f mm, Y = %.3f mm, Z = %.3f mm, R = %.3f deg\n",
           pose.x, pose.y, pose.z, pose.r);

    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        return 1;
    }

    return 0;
}
```

Or run the included read-only example:

```bash
./build/dobot_highlevel /dev/ttyUSB0 pose
```

### Python: read pose and status

```python
from netivex import Dobot

with Dobot("/dev/ttyUSB0") as robot:
    print(robot.get_pose())
    print(robot.get_alarms())
    print(robot.get_queue_index())
    print(robot.get_suction_state())
```

Run the included example from the repository root:

```bash
PYTHONPATH=python python3 python/examples/dobot_highlevel.py /dev/ttyUSB0 pose
```

The Python package currently runs directly from the source tree. An installable package is planned. See the [Python API reference](docs/PYTHON_API.md) for shared-library location options.

## API documentation

- [C API reference](docs/C_API.md) — all public C types and functions.
- [Python API reference](docs/PYTHON_API.md) — currently implemented Python classes, methods and exceptions.

For movement examples, first verify the robot's position, configuration, target reachability and complete motion path. High-level motion requires explicit queue preparation; it clears pending commands. Use a single owner of the robot connection.

Queue controls, software timeouts and communication-error handling are not safety-rated emergency-stop functions. Closing a connection does not guarantee that the robot stops or its outputs switch off.

## Supported and target platforms

| Platform | Status |
| --- | --- |
| Linux x86-64 | Built and tested with physical Dobot hardware |
| Raspberry Pi ARM64 | Next validation target |
| Windows | Planned; no supported transport implementation yet |
| macOS | Planned; no supported transport implementation yet |

The current CMake build provides the POSIX robot transport on Linux. Cross-platform support is a design goal, not a claim that the current version runs unchanged everywhere.

## Roadmap

### Library

- Validate native ARM64 compilation and physical robot communication on Raspberry Pi.
- Prepare the first documented release and Python package installation workflow.
- Extend Python coverage of low-level queue control and PTP configuration.
- Extend device/transport support and diagnostics, including readable alarm descriptions.
- Maintain automated regression tests and define supported firmware/platform configurations.

### Netivex network-based machine vision system

The broader project is intended to connect a Raspberry Pi, a camera, a Dobot Magician and a remote PC client:

- Image acquisition and on-demand image transfer over TCP/IP.
- OpenCV-based object detection and segmentation.
- Camera calibration and mapping detected image coordinates to robot workspace coordinates.
- Local robotic manipulation on Raspberry Pi with a remote client for visualization, telemetry and control requests.
- Monitoring of Cartesian position, joint angles, alarms and queue progress. A software queue mirror is planned; reading the robot's complete internal queue is not currently supported.
- Experimental measurements of transfer time, image-processing time, telemetry latency and jitter.

The intended architecture keeps ownership of serial communication on the Raspberry Pi. Network control requests do not replace independent physical safety measures.

The roadmap describes planned work, not functionality included in this library version. As a small nod to Discworld: if something appears to work by magic, the next task is to write a test that explains why.

## Academic context

Netivex-lib supports a bachelor's thesis on a network-based machine vision and robotic manipulation system. The native library provides the robot-control foundation for that work, while image transmission and processing are separate planned components.

Original experimental code is preserved in `reference/legacy/` for historical comparison.

> Trust the measurements, not just the documentation.
>
> — Josef Nemec, source-code note, 30 December 2026

## Author

Josef Nemec

## License

This project is released under the MIT License.

Copyright (c) 2026 Josef Němec.

See the [LICENSE](LICENSE) file for details.
