
import errno
import os
import pty
import select
import struct
import tempfile
import threading
import time
import unittest

from netivex import Dobot, PinMode


def frame(command, control, params=b""):
    body = bytes([command, control]) + params

    checksum = (-sum(body)) & 0xFF

    return (
        b"\xAA\xAA"
        + bytes([len(body)])
        + body
        + bytes([checksum])
    )


def exchange(command, control, params=b"", reply=b""):
    return (
        frame(command, control, params),
        frame(command, control, reply)
    )


class MockDobot:
    def __init__(self, script):
        self.script = script

        self.master, self.slave = pty.openpty()
        self.device = os.ttyname(self.slave)

        self.error = None
        self.worker = None

    def _read_exact(self, size):
        result = bytearray()

        deadline = time.monotonic() + 4.0

        while len(result) < size:
            remaining = deadline - time.monotonic()

            if remaining <= 0:
                raise TimeoutError("Mock Dobot receive timeout")

            ready, _, _ = select.select(
                [self.master], [], [], remaining
            )

            if not ready:
                raise TimeoutError("Mock Dobot receive timeout")

            data = os.read(
                self.master,
                size - len(result)
            )

            if not data:
                raise RuntimeError("Unexpected end of stream")

            result.extend(data)

        return bytes(result)

    def _serve(self):
        try:
            for expected, response in self.script:
                actual = self._read_exact(len(expected))

                if actual != expected:
                    raise AssertionError(
                        f"Expected: {expected.hex(' ')}\n"
                        f"Actual:   {actual.hex(' ')}"
                    )

                if response is not None:
                    written = 0

                    while written < len(response):
                        written += os.write(
                            self.master,
                            response[written:]
                        )

        except Exception as error:
            self.error = error

    def __enter__(self):
        self.worker = threading.Thread(
            target=self._serve,
            daemon=True
        )

        self.worker.start()

        return self

    def __exit__(self, exc_type, exc_value, traceback):
        try:
            if exc_type is None:
                self.worker.join(timeout=5)

                if self.worker.is_alive():
                    raise AssertionError(
                        "Mock Dobot did not finish"
                    )

                if self.error is not None:
                    raise self.error

                ready, _, _ = select.select(
                    [self.master], [], [], 0
                )

                if ready:
                    unexpected = os.read(self.master, 4096)

                    if unexpected:
                        raise AssertionError(
                            "Unexpected transmitted data: "
                            + unexpected.hex(" ")
                        )

            elif self.error is not None:
                if hasattr(exc_value, "add_note"):
                    exc_value.add_note(str(self.error))

        finally:
            os.close(self.master)
            os.close(self.slave)

        return False


def append_motion(script, command, params, index):
    alarms = bytes(16)

    # Initial alarms and queue index.
    script.append(
        exchange(0x14, 0x00, reply=alarms)
    )

    script.append(
        exchange(
            0xF6, 0x00,
            reply=struct.pack("<Q", index - 1)
        )
    )

    # Enqueue motion.
    script.append(
        exchange(
            command, 0x03,
            params,
            struct.pack("<Q", index)
        )
    )

    # Queue START.
    script.append(exchange(0xF0, 0x01))

    # Target index reached.
    script.append(
        exchange(
            0xF6, 0x00,
            reply=struct.pack("<Q", index)
        )
    )

    script.append(
        exchange(0x14, 0x00, reply=alarms)
    )

    # Queue STOP.
    script.append(exchange(0xF1, 0x01))

    # Final alarm verification.
    script.append(
        exchange(0x14, 0x00, reply=alarms)
    )


class TestDobot(unittest.TestCase):

    # ========================================
    # Device management
    # ========================================

    def test_invalid_device(self):
        with tempfile.TemporaryDirectory() as directory:
            device = os.path.join(
                directory, "nonexistent-device"
            )

            with self.assertRaises(OSError) as error:
                Dobot(device)

            self.assertEqual(
                error.exception.errno,
                errno.ENOENT
            )

    def test_context_manager(self):
        with MockDobot([]) as mock:
            with Dobot(mock.device) as robot:
                self.assertIsNotNone(robot)

            with self.assertRaises(RuntimeError):
                robot.get_pose()

            # Closing an already closed handle is valid.
            robot.close()

    # ========================================
    # Diagnostics
    # ========================================

    def test_diagnostics(self):
        pose_values = (
            200.0, 100.0, 50.0, 10.0,
            1.0, 2.0, 3.0, 4.0
        )

        alarms = bytearray(16)

        # Alarm 18 (0x12).
        alarms[2] = 0x04

        queue_index = 0x1122334455667788

        script = [
            exchange(
                0x0A, 0x00,
                reply=struct.pack("<8f", *pose_values)
            ),

            exchange(
                0x14, 0x00,
                reply=bytes(alarms)
            ),

            exchange(
                0xF6, 0x00,
                reply=struct.pack("<Q", queue_index)
            ),

            exchange(
                0x3E, 0x00,
                reply=b"\x01\x00"
            ),

            exchange(
                0x53, 0x00,
                reply=struct.pack("<2f", 30.0, 20.0)
            ),
        ]

        with MockDobot(script) as mock:
            with Dobot(mock.device) as robot:
                pose = robot.get_pose()

                self.assertEqual(pose.x, 200.0)
                self.assertEqual(pose.y, 100.0)
                self.assertEqual(pose.z, 50.0)
                self.assertEqual(pose.r, 10.0)

                self.assertEqual(pose.j1, 1.0)
                self.assertEqual(pose.j2, 2.0)
                self.assertEqual(pose.j3, 3.0)
                self.assertEqual(pose.j4, 4.0)

                self.assertEqual(
                    robot.get_alarms(), (18,)
                )

                self.assertEqual(
                    robot.get_queue_index(),
                    queue_index
                )

                state = robot.get_suction_state()

                self.assertTrue(state.enabled)
                self.assertFalse(state.sucking)

                params = robot.get_ptp_common_params()

                self.assertEqual(
                    params.velocity_percent, 30.0
                )

                self.assertEqual(
                    params.acceleration_percent, 20.0
                )

    # ========================================
    # PTP configuration
    # ========================================

    def test_ptp_configuration(self):
        params = struct.pack("<2f", 30.0, 20.0)

        script = [
            exchange(0x53, 0x01, params),
            exchange(0x53, 0x00, reply=params),
        ]

        with MockDobot(script) as mock:
            with Dobot(mock.device) as robot:
                robot.set_ptp_common_params(30, 20)

                actual = robot.get_ptp_common_params()

                self.assertEqual(
                    actual.velocity_percent, 30.0
                )

                self.assertEqual(
                    actual.acceleration_percent, 20.0
                )

    # ========================================
    # I/O and suction
    # ========================================

    def test_io(self):
        script = [
            exchange(0x82, 0x01, b"\x0D\x01"),
            exchange(0x83, 0x01, b"\x0D\x01"),
            exchange(0x83, 0x01, b"\x0D\x00"),

            exchange(0x82, 0x01, b"\x0F\x04"),

            exchange(
                0x86, 0x00,
                b"\x0F",
                b"\x0F" + struct.pack("<H", 2032)
            ),
        ]

        with MockDobot(script) as mock:
            with Dobot(mock.device) as robot:
                robot.pin_mode(13, PinMode.DO)

                robot.digital_write(13, 1)
                robot.digital_write(13, 0)

                robot.pin_mode(15, PinMode.ADC)

                self.assertEqual(
                    robot.analog_read(15),
                    2032
                )

    def test_suction(self):
        script = [
            exchange(0x3E, 0x01, b"\x01\x01"),
            exchange(0x3E, 0x01, b"\x01\x00"),
            exchange(0x3E, 0x01, b"\x00\x00"),
        ]

        with MockDobot(script) as mock:
            with Dobot(mock.device) as robot:
                robot.suction_on()
                robot.suction_off()
                robot.suction_disable()

    # ========================================
    # Motion API
    # ========================================

    def test_motion(self):
        script = [
            exchange(0xF1, 0x01),
            exchange(0xF5, 0x01),
        ]

        coords = struct.pack(
            "<4f", 1.0, -2.0, 3.0, -4.0
        )

        append_motion(
            script, 0x1F, bytes(4), 1
        )

        append_motion(
            script, 0x54, b"\x01" + coords, 2
        )

        append_motion(
            script, 0x54, b"\x02" + coords, 3
        )

        append_motion(
            script, 0x54, b"\x00" + coords, 4
        )

        append_motion(
            script, 0x54, b"\x07" + coords, 5
        )

        with MockDobot(script) as mock:
            with Dobot(mock.device) as robot:
                robot.prepare_motion()

                robot.home()

                robot.movj(1, -2, 3, -4)
                robot.movl(1, -2, 3, -4)
                robot.jump(1, -2, 3, -4)
                robot.movl_relative(1, -2, 3, -4)

    # ========================================
    # Error handling
    # ========================================

    def test_unprepared_motion(self):
        with MockDobot([]) as mock:
            with Dobot(mock.device) as robot:
                with self.assertRaises(OSError) as error:
                    robot.home()

                self.assertEqual(
                    error.exception.errno,
                    errno.EPERM
                )

    def test_invalid_arguments(self):
        with MockDobot([]) as mock:
            with Dobot(mock.device) as robot:

                with self.assertRaises(ValueError):
                    robot.pin_mode(0, PinMode.DO)

                with self.assertRaises(ValueError):
                    robot.digital_write(13, 2)

                with self.assertRaises(ValueError):
                    robot.analog_read(21)

                with self.assertRaises(ValueError):
                    robot.home(timeout_ms=0)

                with self.assertRaises(ValueError):
                    robot.movl(
                        float("nan"), 0, 0, 0
                    )

    def test_invalid_adc_response(self):
        script = [
            exchange(
                0x86, 0x00,
                b"\x0F",
                b"\x0F" + struct.pack("<H", 4096)
            )
        ]

        with MockDobot(script) as mock:
            with Dobot(mock.device) as robot:
                with self.assertRaises(OSError) as error:
                    robot.analog_read(15)

                self.assertEqual(
                    error.exception.errno,
                    errno.EPROTO
                )

                # Communication must remain invalidated.
                with self.assertRaises(OSError) as error:
                    robot.get_pose()

                self.assertEqual(
                    error.exception.errno,
                    errno.EIO
                )


if __name__ == "__main__":
    unittest.main(verbosity=2)
