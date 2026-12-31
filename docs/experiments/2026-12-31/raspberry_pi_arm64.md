# Raspberry Pi 4 (ARM64) — validation of Netivex-lib v0.2.0

**Date:** 2026-12-31  
**Author:** Josef Němec  
**Tested revision:** `v0.2.0` (`eaebc83`, abbreviated commit ID)  
**Result:** Native build, 12/12 C test suites, 10/10 Python integration tests and selected physical robot operations passed without source-code modifications.

[Czech version](raspberry_pi_arm64_cz.md) · [Raw ADC samples](raspberry_pi_arm64_adc.csv)

## 1. Purpose

Verify that the published C and Python interfaces work on Linux ARM64 as well as on the previously tested Linux x86-64 platform. Compile the same tagged source code natively, run the automated tests, then verify selected operations with a physical Dobot Magician.

## 2. Test environment

| Item | Observed value |
| --- | --- |
| Hardware | Raspberry Pi 4 Model B Rev 1.5 |
| CPU architecture | `aarch64` |
| OS | Debian GNU/Linux 13 (trixie), 13.8; Raspberry Pi OS 64-bit |
| Kernel | `6.18.65+rpt-rpi-v8` |
| GCC | 14.2.0 (Debian 14.2.0-19) |
| CMake | 3.31.6 |
| Git | 2.47.3 |
| Python | 3.13.5 |
| Robot | Dobot Magician, USB serial interface `/dev/ttyUSB0` |
| Connection to Pi | SSH from a Kubuntu notebook |
| Source state | Detached HEAD at tag `v0.2.0`; no working-tree changes reported |

Native shared library inspection:

```text
build/libnetivex.so: ELF 64-bit LSB shared object, ARM aarch64,
version 1 (SYSV), dynamically linked,
BuildID[sha1]=01c346f25d857ae21cd5293143c4aa13b9a43bde,
with debug_info, not stripped
```

## 3. Reproduction

The following commands reproduce the intended software-only test procedure on a configured Raspberry Pi. The original source tree was checked out at the release tag; no source changes were required.

```bash
git clone --branch v0.2.0 https://github.com/j-nemec/netivex-lib.git
cd netivex-lib
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j"$(nproc)" &&
ctest --test-dir build --output-on-failure &&
PYTHONPATH=python python3 -m unittest discover -s python/tests -v
file -L build/libnetivex.so
git describe --tags --always
git rev-parse --short HEAD
```

## 4. Automated software tests

| C test suite | Result | Elapsed (s) |
| --- | --- | ---: |
| protocol | PASS | 0.00 |
| serialization | PASS | 0.00 |
| queue_wait | PASS | 0.50 |
| ptp | PASS | 0.00 |
| transport | PASS | 0.03 |
| alarms | PASS | 0.00 |
| transaction | PASS | 0.00 |
| suction | PASS | 0.00 |
| io | PASS | 0.00 |
| queue_control | PASS | 0.00 |
| communication | PASS | 0.40 |
| motion | PASS | 2.01 |

CTest reported `100% tests passed, 0 tests failed out of 12` and total real time **2.99 s**. All ten Python integration tests passed: context_manager, diagnostics, invalid_adc_response, invalid_arguments, invalid_device, io, motion, ptp_configuration, suction and unprepared_motion. Python unittest reported **0.035 s**.

Earlier x86-64 results on the development notebook were 12/12 C suites (2.99 s) and 10/10 Python tests (0.009 s). These are individual test-run timings, not standardized performance benchmarks; C tests include deliberate timeout scenarios.

## 5. Physical hardware tests

### 5.1 Read-only diagnostics

Both the C and Python high-level examples reported the same pose to the displayed precision and no active alarms.

| Coordinate | Initial pose (mm or deg) |
| --- | ---: |
| X | 185.336 |
| Y | 142.395 |
| Z | 99.771 |
| R | 37.535 |
| J1 | 37.535 |
| J2 | 13.052 |
| J3 | 12.470 |
| J4 | 0.000 |

Commands:

```bash
./build/dobot_highlevel /dev/ttyUSB0 pose
PYTHONPATH=python python3 python/examples/dobot_highlevel.py /dev/ttyUSB0 pose
```

### 5.2 Relative motion

With PTP common velocity 30% and acceleration 20%, the C demonstration moved +10 mm along Z, and the Python demonstration moved -10 mm along Z. Each example required explicit operator confirmation.

| Stage | X (mm) | Y (mm) | Z (mm) | R (deg) | J2 (deg) | J3 (deg) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Initial | 185.336 | 142.395 | 99.771 | 37.535 | 13.052 | 12.470 |
| C +10 mm | 185.336 | 142.395 | 109.771 | 37.535 | 12.274 | 8.664 |
| Python -10 mm | 185.336 | 142.395 | 99.771 | 37.535 | 13.052 | 12.470 |

J1 remained 37.535 deg and J4 remained 0.000 deg at the reported endpoints. Both operations completed, the demonstrations verified the target pose, and no active alarms were reported. C reported position and rotation differences rounded to zero. The endpoints are device-reported telemetry, not independent mechanical metrology.

Recorded demonstration commands (not universal safe motion instructions):

```bash
./build/dobot_highlevel /dev/ttyUSB0 relative +10
PYTHONPATH=python python3 python/examples/dobot_highlevel.py /dev/ttyUSB0 relative --dz -10
```

### 5.3 Suction

The Python high-level example reported successful state transitions on an unloaded suction cup.

| State | Enabled | Sucking |
| --- | --- | --- |
| Initial | false | false |
| ON | true | true |
| OFF | true | false |
| DISABLE | false | false |

These flags confirm reported control state, not measured vacuum pressure.

### 5.4 GPIO and ADC loopback

The Python example used EIO14 digital output and EIO15 analog input through a verified resistor divider. The sequence was LOW → HIGH → LOW; five samples were logged in each phase.

| Phase | Raw ADC samples | Min | Max | Mean |
| --- | --- | ---: | ---: | ---: |
| LOW 1 | 8, 6, 6, 6, 6 | 6 | 8 | 6.4 |
| HIGH | 2037, 2039, 2040, 2039, 2039 | 2037 | 2040 | 2038.8 |
| LOW 2 | 8, 6, 6, 6, 8 | 6 | 8 | 6.8 |

See the companion CSV for all raw observations. The HIGH range is 3 counts, and its mean is approximately 49.79% of the 12-bit full-scale code (4095). This is a functional loopback test, not an ADC voltage calibration. The physical wiring and voltage limits must be verified before repeating it.

```bash
PYTHONPATH=python python3 python/examples/dobot_highlevel.py /dev/ttyUSB0 suction
PYTHONPATH=python python3 python/examples/dobot_highlevel.py /dev/ttyUSB0 adc
```

## 6. Outcome and limitations

- Native ARM64 shared library confirmed by ELF file inspection.
- 12 C suites and 10 Python integration tests passed; the same counts previously passed on x86-64.
- Physical USB communication, read-only diagnostics and relative motion verified through both interfaces.
- Physical suction control and GPIO/ADC loopback verified through Python (which calls the native C library).
- Remaining motion modes on ARM64 were covered by automated tests; this record does not claim that HOME, MOVJ, absolute MOVL or JUMP were separately exercised on physical ARM64 hardware.
- The unchanged tagged source compiled and ran on both tested architectures. This does not establish support for all hardware, operating systems or firmware versions.

**Safety:** Automatic tests used simulated communication. Physical motion examples require a stationary robot, exclusive communication ownership, a verified complete trajectory, safe workspace and explicit consent to clear pending queue commands. Queue STOP and software timeouts do not replace independent physical safety measures.

The next development milestone is the network-based camera system: TCP/IP communications, OpenCV processing, calibrated camera-to-robot coordinate mapping, and local touchscreen HMI.
