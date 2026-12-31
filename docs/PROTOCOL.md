# Netivex-lib — Dobot Magician binary communication protocol

**Implementation reference · development version 0.0.1 · 31 December 2026**

## 1. Scope and notation

This document specifies the wire formats used by Netivex-lib for the Dobot Magician. It complements the public [C API reference](C_API.md) and [Python API reference](PYTHON_API.md). It covers the 17 command IDs and 26 operation variants implemented at this development milestone; it is not a specification of every command supported by Dobot firmware.

The reference is based on the project's recorded source excerpts, test vectors, USB capture analysis and hardware experiments from 29–31 December 2026. The core-layer description follows the recorded implementation; the complete current repository and original USB recording were not independently re-read for this document. The original manufacturer documentation is not reproduced. Device-specific observations must not be generalized to all firmware revisions.

- TX: host to robot; RX: robot to host.
- All frame dumps and ID/CTRL/MODE columns use hexadecimal bytes, without a `0x` prefix.
- B means byte (8 bits). Lengths and offsets are decimal unless explicitly marked hexadecimal.
- Payload offsets begin at zero in PARAMS, not at the start of the complete frame. Add 5 to obtain the corresponding frame offset.
- ACK means a structurally valid reply with the expected ID and CTRL and no payload, not necessarily verification of the requested physical action.
- Unless explicitly identified as observed, hexadecimal examples are calculated illustrative frames or known test vectors. They are not new USB captures. Motion and output values demonstrate serialization, not instructions to execute them on hardware.

## 2. Implementation architecture

```text
C / Python application
        |
Public Dobot API (include/netivex.h)
        |
src/dobot/   command ID, CTRL, payload    <--> src/core/serialization.c
        |
nv_dobot_exchange / nv_dobot_exchange_until
        |
src/core/transaction.c
        +----> src/core/protocol.c          frame encode/decode
        |
        +----> src/transport/serial_posix.c  POSIX serial byte stream
                        |
                   Dobot Magician
```

The serialization layer is called by command handlers to build and decode PARAMS; it does not itself send frames. The architecture keeps packet framing independent of particular robot commands and makes it possible to test the codec without hardware.

| Source file | Responsibility |
| --- | --- |
| `src/core/protocol.h`, `protocol.c` | Frame constants, checksum, encoding, decoding and structural checks. |
| `src/core/serialization.h`, `serialization.c` | Explicit little-endian conversion between numeric C values and byte arrays. |
| `src/core/transaction.h`, `transaction.c` | One request/reply transaction, transport calls, response correlation and exact payload length. |
| `src/transport/serial.h`, `serial_posix.c` | Serial-port configuration, complete writes, exact reads and monotonic deadlines. |
| `src/dobot/device.c`, `device_internal.h` | Connection lifecycle, communication validity and device exchange wrapper. |
| `src/dobot/pose.c`, `alarms.c`, `queue.c`, `home.c`, `ptp.c`, `suction.c`, `io.c` | Command-specific layouts, validation and interpretation. |
| `src/dobot/motion.c` | High-level composition of queue and movement operations. |

## 3. Transport

The implemented Linux transport uses a POSIX serial device (for example `/dev/ttyUSB0`) with:

| Parameter | Setting |
| --- | --- |
| Bit rate | 115200 baud |
| Data bits | 8 |
| Parity | None |
| Stop bits | 1 (8N1) |
| Terminal mode | Raw, binary |
| Hardware/software flow control | Disabled |
| DTR/RTS | Explicitly cleared |
| Access | Non-blocking, exclusive (`TIOCEXCL`), one owner |

There is no ASCII line terminator. The byte stream may be delivered in several partial reads or writes. The transport therefore loops until all requested bytes have been transferred or the absolute deadline expires. USB capture packet boundaries are not Dobot frame boundaries; one frame may be split across transport transfers.

## 4. Common frame format

```text
+------+------+------+------+------+-----------------+------+
|  AA  |  AA  | LEN  |  ID  | CTRL | PARAMS (N bytes)| CHK  |
+------+------+------+------+------+-----------------+------+
   0      1      2      3      4       5 ... 4+N       5+N
```

| Field | Width | Description |
| --- | ---: | --- |
| Header | 2 B | Fixed bytes `AA AA`, in that order. |
| LEN | 1 B | Length of ID + CTRL + PARAMS. Does not include header, LEN itself or CHK. |
| ID | 1 B | Command identifier. |
| CTRL | 1 B | Read/write and queue selection. |
| PARAMS | N B | Command-specific binary data; may be empty. |
| CHK | 1 B | Additive two's-complement checksum of ID, CTRL and PARAMS. |

```text
LEN = N + 2
total_frame_length = LEN + 4 = N + 6
2 <= LEN <= 255
0 <= N <= 253
6 <= total_frame_length <= 259
```

Example: GetPose TX contains no data, hence LEN is `02`. A GetPose RX contains 32 data bytes, hence LEN is `22` (34 decimal) and the entire frame is 38 bytes.

The recorded codec constants are `NV_FRAME_HEADER` (0xAA), `NV_FRAME_MIN_SIZE` (6), `NV_FRAME_MAX_SIZE` (259) and `NV_MAX_PARAMS_SIZE` (253).

### 4.1 CTRL

| CTRL | Binary | RW bit 0 | Queue bit 1 | Meaning in Netivex |
| --- | --- | ---: | ---: | --- |
| 00 | 00000000 | 0 | 0 | Read |
| 01 | 00000001 | 1 | 0 | Immediate write/control |
| 03 | 00000011 | 1 | 1 | Queued write |

Only these CTRL values are used by the operations documented here. Unused bits and other combinations are outside the implemented command set. For the documented reply contracts, ID and CTRL must equal those of the request. Queued movement responses return an assigned index instead of an empty ACK.

### 4.2 Checksum

```text
S   = ID + CTRL + sum(PARAMS)
CHK = (-S) mod 256
(ID + CTRL + sum(PARAMS) + CHK) mod 256 = 0
```

The header and length byte are excluded. The following C fragment expresses the arithmetic of `nv_checksum()`:

```c
uint8_t sum = 0;
for (size_t i = 0; i < length; ++i)
    sum = (uint8_t)(sum + data[i]);
return (uint8_t)(0u - sum);
```

A worked example, configuring EIO14 as DO:

```text
AA AA 04 82 01 0E 01 6E

S   = 0x82 + 0x01 + 0x0E + 0x01 = 0x92
CHK = 0x100 - 0x92 = 0x6E
0x92 + 0x6E = 0x100 -> 0x00 modulo 256
```

A single corrupted data byte changes this checksum, but mutually compensating byte changes or byte reordering can leave it unchanged. It is not a CRC, an authentication mechanism or a safety check.

## 5. Numeric encoding and byte order

### 5.1 Little Endian versus Big Endian

Little Endian (LE) stores the least significant byte first. Big Endian (BE), commonly used for multi-byte network-order integers, stores the most significant byte first.

| Numeric bit pattern | Width | LE byte order | BE byte order |
| --- | ---: | --- | --- |
| `0x1234` | 16 | `34 12` | `12 34` |
| `0x12345678` | 32 | `78 56 34 12` | `12 34 56 78` |
| `0x0123456789ABCDEF` | 64 | `EF CD AB 89 67 45 23 01` | `01 23 45 67 89 AB CD EF` |

Dobot multi-byte fields used by Netivex are LE. ID, CTRL, LEN, MODE, pin addresses, flag bytes and checksum are individually one byte and have no endianness. The alarm payload is a byte array rather than a single integer. The frame header is a fixed byte sequence.

Even on little-endian hosts, the implementation explicitly serializes numeric fields instead of sending a C structure directly. Native padding, alignment, type representation and host byte order are not wire-format guarantees. This is especially important when porting to another processor or binding the library through `ctypes`. Network protocols built on top of Netivex may independently choose their own byte order; TCP/IP does not automatically change the byte order of application data.

### 5.2 Unsigned integers

Queue indices are unsigned 64-bit integers; ADC values are transported in 16 bits. For a little-endian byte array `b`, the value equals the sum of `b[i] * 2^(8*i)`.

```c
uint64_t value = 0;
for (unsigned int i = 0; i < 8; ++i)
    value |= (uint64_t)data[i] << (8 * i);
```

The cast before shifting is important: the operation must be performed at the intended integer width. The reverse conversion extracts successive bytes using right shifts and truncation to `uint8_t`.

```text
queue index 42: 2A 00 00 00 00 00 00 00
ADC value 4095: FF 0F
```

### 5.3 IEEE 754 binary32 floats

Cartesian coordinates, angles and PTP configuration values use 32-bit floating-point data (one sign bit, eight exponent bits, 23 fraction bits). For normal values the significand has an implicit leading 1 and the exponent has bias 127.

| Value | Binary32 bits (hex) | LE wire bytes |
| --- | --- | --- |
| 1.0 | 3F800000 | `00 00 80 3F` |
| 2.0 | 40000000 | `00 00 00 40` |
| -10.0 | C1200000 | `00 00 20 C1` |
| 20.0 | 41A00000 | `00 00 A0 41` |
| 30.0 | 41F00000 | `00 00 F0 41` |

The conversion must preserve the bit representation, not numerically convert `float` to an integer. The recorded implementation checks the required float width and binary32 characteristics at compile time. It uses `memcpy` between a float and its 32-bit representation and explicit byte shifts (on conventional platforms where the integer and floating-point representations have compatible byte ordering).

```c
uint32_t bits;
memcpy(&bits, &value, sizeof(bits));
for (unsigned int i = 0; i < 4; ++i)
    data[i] = (uint8_t)(bits >> (8 * i));
```

Decoding reconstructs the integer bit pattern and copies it into a float. The codec alone does not reject NaN or infinity; the command-specific layer validates finite numeric values. The serializer assumes that the caller provides a valid buffer of the required size.

### 5.4 Serialization functions

| Internal function | Bytes | Direction |
| --- | ---: | --- |
| `nv_encode_u64_le` | 8 | uint64_t → LE |
| `nv_decode_u64_le` | 8 | LE → uint64_t |
| `nv_encode_f32_le` | 4 | float → LE |
| `nv_decode_f32_le` | 4 | LE → float |

ADC uint16_t decoding is implemented directly in `src/dobot/io.c` with byte shifts. These functions are internal building blocks, not part of the stable public API.

## 6. Codec and transaction processing

### 6.1 Frame encoder and decoder

The recorded `nv_frame_encode()` accepts ID, CTRL, input payload and length, destination buffer and capacity. It returns the number of encoded bytes or zero on failure. It checks the destination, the maximum payload length, non-null payload for nonzero length and output capacity before encoding.

`nv_frame_decode()` validates the complete frame: pointers, minimum/maximum length, fixed header, LEN >= 2, exact length implied by LEN and the checksum. On success it exposes the ID, CTRL, a pointer to PARAMS and payload length in `nv_frame_view_t`. Failure returns zero. The view refers to the original frame buffer, so it remains valid only while that buffer is alive and unchanged.

The recorded internal interface is:

```c
uint8_t nv_checksum(const uint8_t *data, size_t length);

size_t nv_frame_encode(uint8_t id, uint8_t ctrl,
                       const uint8_t *params, size_t params_length,
                       uint8_t *frame, size_t frame_capacity);

typedef struct {
    uint8_t id;
    uint8_t ctrl;
    const uint8_t *params;
    size_t params_length;
} nv_frame_view_t;

size_t nv_frame_decode(const uint8_t *frame, size_t frame_length,
                       nv_frame_view_t *decoded);
```

The decoder returns the validated full frame length. Buffer capacities must reflect actual available memory, and the encoding input and output buffers must not overlap. The decoder view is not a copy; zero-length PARAMS must not be dereferenced.

### 6.2 Transactions and deadlines

`nv_transaction()` creates an absolute deadline from a relative timeout; `nv_transaction_until()` accepts a precomputed absolute deadline. The common request/reply logic is:

1. Validate payload and expected response capacity; encode the TX frame.
2. Write the entire TX frame.
3. Read exactly three bytes: AA, AA, LEN.
4. Reject a wrong header or LEN below 2. Derive RX length = LEN + 4.
5. Read the remaining LEN + 1 bytes using the same deadline.
6. Decode and verify the checksum and complete frame structure.
7. Require matching ID, matching CTRL and exact expected RX payload length.
8. Copy only the validated PARAMS into the caller's buffer; return 0.

The transport uses `CLOCK_MONOTONIC` and `poll()` to bound the I/O. It handles partial transfers and interruptions without granting a fresh timeout for every byte. The device wrapper has a default transaction timeout of 2000 ms; an enclosing operation deadline may be shorter. The transaction is not an atomic rollback operation: a valid request may have been executed even if the response is lost.

The recorded parser expects the next response to start with a valid header. It does not scan indefinitely for a new frame or blindly retry commands. Only one request is outstanding on the connection; the implemented frame format contains no separate transaction sequence ID.

### 6.3 Error classification

| Condition | Typical error |
| --- | --- |
| Invalid arguments, insufficient destination capacity | `EINVAL` |
| Wrong header, checksum, length, ID or CTRL | `EPROTO` |
| Expired deadline | `ETIMEDOUT` |
| Broken or invalid communication | `EIO` or propagated transport errno |
| Active alarm during a motion sequence | `ECANCELED` |
| High-level motion not prepared | `EPERM` |

Device-level response checks additionally reject invalid semantic content (for example an ADC reply with the wrong pin or a value above 4095). Invalid communication prevents further exchanges and invalidates motion readiness. Recovery is an explicit application-level decision after inspecting the physical state, not an automatic resend.

## 7. Implemented command matrix

TX and RX sizes below include both the PARAMS size and the complete frame size. Operations with the same ID and different CTRL or MODE are listed separately. Every row has complete example frames in Section 14.
| ID / CTRL | Operation | C function | TX payload / frame (B) | RX payload / frame (B) |
| --- | --- | --- | ---: | ---: |
| `0A/00` | GetPose | `nv_dobot_get_pose` | 0 / 6 | 32 / 38 |
| `14/00` | GetAlarms | `nv_dobot_get_alarms` | 0 / 6 | 16 / 22 |
| `14/01` | ClearAlarms | `nv_dobot_clear_alarms` | 0 / 6 | 0 / 6 |
| `F0/01` | QueueStart | `nv_dobot_queue_start` | 0 / 6 | 0 / 6 |
| `F1/01` | QueueStop | `nv_dobot_queue_stop` | 0 / 6 | 0 / 6 |
| `F2/01` | QueueForceStop | `nv_dobot_queue_force_stop` | 0 / 6 | 0 / 6 |
| `F5/01` | QueueClear | `nv_dobot_queue_clear` | 0 / 6 | 0 / 6 |
| `F6/00` | QueueGetIndex | `nv_dobot_queue_get_index` | 0 / 6 | 8 / 14 |
| `1F/03` | HOME | `nv_dobot_home_enqueue` | 4 / 10 | 8 / 14 |
| `50/00` | PTP Joint GET | `nv_dobot_ptp_get_joint_params` | 0 / 6 | 32 / 38 |
| `50/01` | PTP Joint SET | `nv_dobot_ptp_set_joint_params` | 32 / 38 | 0 / 6 |
| `51/00` | PTP Coordinate GET | `nv_dobot_ptp_get_coordinate_params` | 0 / 6 | 16 / 22 |
| `51/01` | PTP Coordinate SET | `nv_dobot_ptp_set_coordinate_params` | 16 / 22 | 0 / 6 |
| `52/00` | PTP Jump GET | `nv_dobot_ptp_get_jump_params` | 0 / 6 | 8 / 14 |
| `52/01` | PTP Jump SET | `nv_dobot_ptp_set_jump_params` | 8 / 14 | 0 / 6 |
| `53/00` | PTP Common GET | `nv_dobot_ptp_get_common_params` | 0 / 6 | 8 / 14 |
| `53/01` | PTP Common SET | `nv_dobot_ptp_set_common_params` | 8 / 14 | 0 / 6 |
| `54/03` | JUMP | `nv_dobot_jump_enqueue` | 17 / 23 | 8 / 14 |
| `54/03` | MOVJ | `nv_dobot_movj_enqueue` | 17 / 23 | 8 / 14 |
| `54/03` | MOVL | `nv_dobot_movl_enqueue` | 17 / 23 | 8 / 14 |
| `54/03` | MOVL relative | `nv_dobot_movl_relative_enqueue` | 17 / 23 | 8 / 14 |
| `3E/00` | Suction GET | `nv_dobot_suction_get` | 0 / 6 | 2 / 8 |
| `3E/01` | Suction SET | `nv_dobot_suction_set` | 2 / 8 | 0 / 6 |
| `82/01` | I/O multiplex SET | `nv_dobot_io_set_mode` | 2 / 8 | 0 / 6 |
| `83/01` | Digital output SET | `nv_dobot_digital_output_set` | 2 / 8 | 0 / 6 |
| `86/00` | Analog input GET | `nv_dobot_io_get_adc` | 1 / 7 | 3 / 9 |

## 8. Telemetry and alarms

### 8.1 GetPose — 0A/00

TX contains no parameters. RX has 32 bytes, eight consecutive binary32 LE values:

| Field | PARAMS offset | Frame offset | Unit |
| --- | ---: | ---: | --- |
| X | 0 | 5 | mm |
| Y | 4 | 9 | mm |
| Z | 8 | 13 | mm |
| R | 12 | 17 | degrees |
| J1 | 16 | 21 | degrees |
| J2 | 20 | 25 | degrees |
| J3 | 24 | 29 | degrees |
| J4 | 28 | 33 | degrees |

The reported values describe the robot's pose; they are not an independent position measurement. Non-finite decoded values are rejected.

### 8.2 GetAlarms and ClearAlarms — 14/00 and 14/01

GET returns exactly 16 mask bytes (128 alarm IDs). Alarm n is located in PARAMS byte `n / 8`, bit `n % 8`, with the least significant bit numbered zero.

```c
unsigned int byte_index = alarm_id / 8u;
unsigned int bit_index = alarm_id % 8u;
int active = (alarms.bits[byte_index] >> bit_index) & 1u;
```

For alarm 18 (hex 12), byte index = 2 and bit index = 2. A mask containing only this alarm has `04` at PARAMS offset 2 (frame offset 7). The active alarm seen on 31 December during a JUMP test was ID 18; the example in Section 14 is a calculated single-alarm frame, not its raw capture.

CLEAR sends no PARAMS and expects an empty ACK. It does not remove a mechanical fault or restart the queue. `nv_alarms_is_active()` simply examines the already-read mask in local memory; no separate command is transmitted.

## 9. Queue control and HOME

| ID / CTRL | Operation | Wire meaning |
| --- | --- | --- |
| F0/01 | Start | Request execution of commands currently queued. |
| F1/01 | Stop | Request stopping queue execution. |
| F2/01 | Force stop | Send the distinct force-stop queue command. |
| F5/01 | Clear | Request discarding pending queued commands. |
| F6/00 | Get index | Read current index, uint64_t LE at PARAMS offset 0. |

All four write/control operations have zero TX and RX data bytes; their complete frames are six bytes. They are distinct IDs, not subcommands of a common ID. A returned index is not the number of queued entries; the current API cannot read the complete queue contents.

HOME uses ID `1F`, CTRL `03`. Its TX contains four zero bytes (documented implementation parameter data); its RX contains the assigned uint64_t LE queue index. The TX has LEN `06`, while the RX has LEN `0A`. No Cartesian target is supplied in this HOME payload.

Enqueueing and execution are distinct. A queued command may start immediately if queue execution is already enabled. Receipt of the assigned index does not establish completion. The queue-wait API polls index and alarms, rejects invalid index progression and waits for the target under a shared deadline. The high-level motion API explicitly prepares the queue (STOP/CLEAR), then checks alarms and initial index, enqueues the move, verifies the assigned index, starts the queue, waits, requests STOP and checks alarms again.

Software STOP and FORCE STOP are not safety-rated emergency-stop functions. A lost reply can leave the actual robot state unknown.

## 10. PTP configuration and movement

### 10.1 PTP Joint parameters — 50/00 GET, 50/01 SET

Payload size is 32 bytes. GET has empty TX and this payload in RX; SET transmits the same layout and expects an empty ACK.

| Fields | PARAMS offsets | Type |
| --- | --- | --- |
| Velocity J1, J2, J3, J4 | 0, 4, 8, 12 | f32 LE each |
| Acceleration J1, J2, J3, J4 | 16, 20, 24, 28 | f32 LE each |

Velocities are grouped first, followed by accelerations, not interleaved by joint. Values use device protocol units; the library validates finite positive parameters but does not establish universal mechanical limits.

### 10.2 PTP Coordinate parameters — 51/00 GET, 51/01 SET

Payload size is 16 bytes, with the same GET/SET pattern.

| Field | PARAMS offset | Type |
| --- | ---: | --- |
| XYZ velocity | 0 | f32 LE |
| R velocity | 4 | f32 LE |
| XYZ acceleration | 8 | f32 LE |
| R acceleration | 12 | f32 LE |

Parameters use device protocol units. Unlike PTP Common, these fields are not percentages. Set values must be finite and positive.

### 10.3 PTP Jump parameters — 52/00 GET, 52/01 SET

| Field | PARAMS offset | Type / unit |
| --- | ---: | --- |
| Jump height | 0 | f32 LE, mm |
| Z limit | 4 | f32 LE, mm |

Eight bytes in GET RX or SET TX. Both values must be finite; jump height is non-negative. Setting these values does not enqueue a motion. The configured jump path and robot reachability matter independently of the encoding.

### 10.4 PTP Common parameters — 53/00 GET, 53/01 SET

| Field | PARAMS offset | Type / unit |
| --- | ---: | --- |
| Velocity | 0 | f32 LE, percent |
| Acceleration | 4 | f32 LE, percent |

Eight bytes in GET RX or SET TX. Both set values must be finite and between 1 and 100 inclusive. Example 30% / 20% serializes to `00 00 F0 41 00 00 A0 41`. On 31 December the user read 80% / 80%, set 30% / 20%, and read back 30% / 20%. The values are ratios, not measured speed in mm/s.

### 10.5 PTP command — 54/03

All implemented PTP motion modes share a single ID/CTRL pair. The first parameter byte selects the mode; the following 16 bytes carry four binary32 LE values.

| Field | PARAMS offset | Frame offset | Size |
| --- | ---: | ---: | ---: |
| MODE | 0 | 5 | 1 |
| X or dX | 1 | 6 | 4 |
| Y or dY | 5 | 10 | 4 |
| Z or dZ | 9 | 14 | 4 |
| R or dR | 13 | 18 | 4 |

| MODE | Interpretation |
| --- | --- |
| 00 | JUMP to an absolute Cartesian target using configured jump parameters. |
| 01 | MOVJ to an absolute Cartesian target using joint interpolation. |
| 02 | MOVL to an absolute Cartesian target in linear motion mode. |
| 07 | Relative MOVL; values are coordinate and rotation increments. |

XYZ are expressed in mm and R in degrees; for relative motion the fields are increments in the same units. The TX payload is exactly 17 bytes; LEN is `13` (19 decimal); total TX length is 23 bytes. RX carries only the assigned 8-byte LE queue index. The non-aligned float offsets 1, 5, 9 and 13 are a reason not to cast the byte buffer to a C structure.

Changing the MODE byte changes the checksum even if all other values remain identical. For illustrative values 1, 2, 3, 4, the four mode checksums are 6A, 69, 68 and 63 respectively (see Section 14). These values are test vectors only, not verified reachable targets.

## 11. Suction end effector — 3E

| Operation | CTRL | TX PARAMS | RX PARAMS |
| --- | --- | --- | --- |
| GET | 00 | Empty | enabled, sucking |
| SET | 01 | enabled, sucking | Empty ACK |

Both flags are single bytes at offsets 0 and 1, not bits packed into one byte. Valid write combinations are:

| State | enabled | sucking | Complete TX |
| --- | ---: | ---: | --- |
| ON | 1 | 1 | `AA AA 04 3E 01 01 01 BF` |
| OFF | 1 | 0 | `AA AA 04 3E 01 01 00 C0` |
| DISABLE | 0 | 0 | `AA AA 04 3E 01 00 00 C1` |

The SET ACK is `AA AA 02 3E 01 C1` in all three cases. GET rejects flag values above 1; SET also rejects enabled=0 with sucking=1. These flags describe commanded/reported control state, not a sensor measurement of vacuum or grip quality.

## 12. I/O multiplexing, digital output and ADC

### 12.1 Multiplexer SET — 82/01

TX has exactly two independent uint8_t fields:

| PARAMS offset | Field |
| ---: | --- |
| 0 | Pin address (EIO number) |
| 1 | Multiplexer mode |

| Mode | Value in Netivex | Meaning |
| --- | ---: | --- |
| DUMMY | 0 | Unassigned/dummy |
| DO | 1 | Digital output |
| PWM | 2 | Pulse-width modulation |
| DI | 3 | Digital input |
| ADC | 4 | Analog input |

Pin addresses 1–20 are accepted by the library; this is not a claim that all pins support every mode. DI reading and PWM duty control are not currently implemented. RX is an empty ACK.

Examples (configuration, not output level):

```text
EIO13 -> DO   TX AA AA 04 82 01 0D 01 6F
EIO14 -> DO   TX AA AA 04 82 01 0E 01 6E
EIO15 -> ADC  TX AA AA 04 82 01 0F 04 6A
              RX AA AA 02 82 01 7D
```

### 12.2 Digital output SET — 83/01

TX has two uint8_t fields: pin address at offset 0 and logical output level at offset 1. The level is 0 or 1. RX contains no data.

```text
EIO13 LOW     TX AA AA 04 83 01 0D 00 6F
EIO13 HIGH    TX AA AA 04 83 01 0D 01 6E
              RX AA AA 02 83 01 7C
```

The last data byte of command 83 selects LOW/HIGH. The last data byte of command 82 selects the pin function. They are different fields in different commands. Writing HIGH does not implicitly configure DO, nor does the ACK independently confirm voltage at the terminal.

### 12.3 Analog input GET — 86/00

TX contains one uint8_t pin address; RX contains three bytes:

| PARAMS offset | Frame offset | Field |
| ---: | ---: | --- |
| 0 | 5 | Returned pin address |
| 1 | 6 | ADC low byte (LSB) |
| 2 | 7 | ADC high byte (MSB) |

```text
TX EIO15: AA AA 03 86 00 0F 6B
RX 11:    AA AA 05 86 00 0F 0B 00 60
RX 4095:  AA AA 05 86 00 0F FF 0F 5D
```

```c
uint16_t raw = (uint16_t)(response[1] |
                          ((uint16_t)response[2] << 8));
```

For FF 0F, the result is 255 + 15 × 256 = 4095. The transmitted integer has a width of 16 bits but the accepted range is 0–4095 (12-bit code). The echoed address must match the request. A wrong address or a value exceeding 4095 triggers EPROTO and invalidates communication; the caller's output is not replaced by the invalid value.

For example, the following has a correct frame checksum but an out-of-range ADC code (4096) and must be rejected:

```text
RX AA AA 05 86 00 0F 00 10 5B
```

ADC output is a raw count, not a calibrated voltage. Physical input voltage, pin electrical limits and reference characteristics must be verified independently.

### 12.4 Experimental discrepancy in published documentation (30 December 2026)

During development a digital-output test returned syntactically valid ACKs for HIGH and LOW, but EIO13 remained at 0 V. The earlier reference program also failed to change the measured output. The problem was traced to the pin's multiplexed function and a discrepancy between the versions of the manufacturer documentation used during development.

| Mode | Dobot Communication Protocol V1.1.5, as consulted in the project | API Description V1.2.3 / Netivex mapping |
| --- | ---: | ---: |
| DUMMY | 0 | 0 |
| DO | **2** | **1** |
| PWM | **1** | **2** |
| DI | 3 | 3 |
| ADC | 4 | 4 |

The earlier project compared the documents and found DO and PWM interchanged. The USB capture analysis in the project record identified these frames (recorded from `ADC(1).pcapng`; packet numbers refer to that original recording):

| Packet | Operation | Observed TX |
| ---: | --- | --- |
| 251 | EIO15 configured as ADC | `AA AA 04 82 01 0F 04 6A` |
| 263 | EIO14 configured as DO | `AA AA 04 82 01 0E 01 6E` |
| 271 | EIO14 set HIGH | `AA AA 04 83 01 0E 01 6D` |

The decisive field in the second row is MODE = 01, not 02. The old mapping could have produced a structurally valid packet `AA AA 04 82 01 0E 02 6D` while selecting the wrong mode. A checksum or ACK alone cannot detect this semantic error.

Netivex adopts DO=1, PWM=2. After correction, independent voltage measurements reported approximately 5.0 V on EIO13 and 3.3 V on EIO14 when HIGH. On 31 December, the C loopback using EIO14 and a previously verified resistor divider at EIO15 produced ADC samples near 6 in LOW and 2032 in HIGH; the measured analog node was approximately 1.6 V. The Python loopback subsequently reproduced the low/high distinction.

These observations verify the DO mapping and the tested ADC configuration on the project robot. They do not independently establish PWM behavior, every pin's electrical specification, or compatibility with all firmware. The named documentation versions and packet numbers are retained as recorded in the historical project notes; no new manufacturer-document or raw-capture inspection was performed here.

The incident demonstrates three independent levels of verification: structurally correct framing, correct command semantics, and physical measurement. All three are needed when testing an electrical output.

## 13. Testing and reproducibility

| Test suite | Focus |
| --- | --- |
| `protocol` | Known frame/checksum vectors and rejection of malformed frames. |
| `serialization` | Known LE byte patterns and numeric conversions. |
| `transport` | Byte-stream transfer and timeout behavior. |
| `transaction` | Exact TX/RX framing, response correlation and rejection. |
| `alarms`, `ptp`, `suction`, `io`, `queue_control` | Command-specific payloads and validation. |
| `queue_wait`, `communication`, `motion` | Queue progress, failure handling and composed sequences. |
| Python integration tests | Native library calls through ctypes, simulated Linux PTY, protocol and API behavior. |

As recorded on 31 December, 12/12 C test suites and 10/10 Python integration tests passed on Linux x86-64. The project's hardware experiments also cover actual HOME/PTP, alarm handling, suction and I/O. They are not proof of all firmware combinations or mechanical safety. ARM64 verification remains a separate milestone.

References for implementation and provenance: `include/netivex.h`; the source and test paths above; historical project documents *Netivex-lib_Atlas_prikazu_a_komunikacnich_ramcu.pdf* (29 December), *Netivex-lib_01_Vyvoj_knihovny_studijni_skripta.pdf*, *Netivex-lib_02_Transport_transakce_a_API_studijni_skripta.pdf*, *Netivex-lib_04_PTP_IO_Pick_and_Place_studijni_skripta.pdf* (30 December; especially pp. 16–22), and user-provided terminal output from 31 December. The updated command formats supersede the implementation-status labels in the older atlas.

## 14. Complete hexadecimal reference vectors

Each pair below represents a full request and expected structurally valid reply. Values that vary by device state (pose, alarm mask, indices, parameters and ADC) are illustrative samples unless specified above. Each frame has independently calculated LEN and checksum. Do not send the movement or output examples to a physical robot solely because the byte encoding is correct.
### 0A/00 — GetPose

Model pose X/Y/Z/R/J1–J4 = 1…8.

```text
TX  AA AA 02 0A 00 F6
RX  AA AA 22 0A 00 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 00 00 A0 40 00 00 C0 40 00 00 E0 40 00 00 00 41 76
```

### 14/00 — GetAlarms

Model: only alarm 18 is active.

```text
TX  AA AA 02 14 00 EC
RX  AA AA 12 14 00 00 00 04 00 00 00 00 00 00 00 00 00 00 00 00 00 E8
```

### 14/01 — ClearAlarms

```text
TX  AA AA 02 14 01 EB
RX  AA AA 02 14 01 EB
```

### F0/01 — QueueStart

```text
TX  AA AA 02 F0 01 0F
RX  AA AA 02 F0 01 0F
```

### F1/01 — QueueStop

```text
TX  AA AA 02 F1 01 0E
RX  AA AA 02 F1 01 0E
```

### F2/01 — QueueForceStop

```text
TX  AA AA 02 F2 01 0D
RX  AA AA 02 F2 01 0D
```

### F5/01 — QueueClear

```text
TX  AA AA 02 F5 01 0A
RX  AA AA 02 F5 01 0A
```

### F6/00 — QueueGetIndex

Current index = 1.

```text
TX  AA AA 02 F6 00 0A
RX  AA AA 0A F6 00 01 00 00 00 00 00 00 00 09
```

### 1F/03 — HOME

Four zero request bytes; assigned index = 2.

```text
TX  AA AA 06 1F 03 00 00 00 00 DE
RX  AA AA 0A 1F 03 02 00 00 00 00 00 00 00 DC
```

### 50/00 — PTP Joint GET

Model values 1…8.

```text
TX  AA AA 02 50 00 B0
RX  AA AA 22 50 00 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 00 00 A0 40 00 00 C0 40 00 00 E0 40 00 00 00 41 30
```

### 50/01 — PTP Joint SET

Model values 1…8.

```text
TX  AA AA 22 50 01 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 00 00 A0 40 00 00 C0 40 00 00 E0 40 00 00 00 41 2F
RX  AA AA 02 50 01 AF
```

### 51/00 — PTP Coordinate GET

Model values 1…4.

```text
TX  AA AA 02 51 00 AF
RX  AA AA 12 51 00 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 70
```

### 51/01 — PTP Coordinate SET

Model values 1…4.

```text
TX  AA AA 12 51 01 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 6F
RX  AA AA 02 51 01 AE
```

### 52/00 — PTP Jump GET

Model jump height 20 mm, Z limit 100 mm.

```text
TX  AA AA 02 52 00 AE
RX  AA AA 0A 52 00 00 00 A0 41 00 00 C8 42 C3
```

### 52/01 — PTP Jump SET

Model jump height 20 mm, Z limit 100 mm.

```text
TX  AA AA 0A 52 01 00 00 A0 41 00 00 C8 42 C2
RX  AA AA 02 52 01 AD
```

### 53/00 — PTP Common GET

Velocity 30%, acceleration 20%.

```text
TX  AA AA 02 53 00 AD
RX  AA AA 0A 53 00 00 00 F0 41 00 00 A0 41 9B
```

### 53/01 — PTP Common SET

Velocity 30%, acceleration 20%.

```text
TX  AA AA 0A 53 01 00 00 F0 41 00 00 A0 41 9A
RX  AA AA 02 53 01 AC
```

### 54/03 — JUMP

MODE = 00; test values 1, 2, 3, 4; assigned index 42.

```text
TX  AA AA 13 54 03 00 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 6A
RX  AA AA 0A 54 03 2A 00 00 00 00 00 00 00 7F
```

### 54/03 — MOVJ

MODE = 01; test values 1, 2, 3, 4; assigned index 42.

```text
TX  AA AA 13 54 03 01 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 69
RX  AA AA 0A 54 03 2A 00 00 00 00 00 00 00 7F
```

### 54/03 — MOVL

MODE = 02; test values 1, 2, 3, 4; assigned index 42.

```text
TX  AA AA 13 54 03 02 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 68
RX  AA AA 0A 54 03 2A 00 00 00 00 00 00 00 7F
```

### 54/03 — MOVL relative

MODE = 07; test values 1, 2, 3, 4; assigned index 42.

```text
TX  AA AA 13 54 03 07 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 63
RX  AA AA 0A 54 03 2A 00 00 00 00 00 00 00 7F
```

### 3E/00 — Suction GET

Both flags = 1.

```text
TX  AA AA 02 3E 00 C2
RX  AA AA 04 3E 00 01 01 C0
```

### 3E/01 — Suction SET

ON; OFF and DISABLE variants below.

```text
TX  AA AA 04 3E 01 01 01 BF
RX  AA AA 02 3E 01 C1
```

### 82/01 — I/O multiplex SET

EIO13 → DO; alternative EIO15 → ADC below.

```text
TX  AA AA 04 82 01 0D 01 6F
RX  AA AA 02 82 01 7D
```

### 83/01 — Digital output SET

EIO13 HIGH; LOW variant below.

```text
TX  AA AA 04 83 01 0D 01 6E
RX  AA AA 02 83 01 7C
```

### 86/00 — Analog input GET

EIO15, raw value 4095.

```text
TX  AA AA 03 86 00 0F 6B
RX  AA AA 05 86 00 0F FF 0F 5D
```
