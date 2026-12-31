
import ctypes as ct
import os
import math
import operator

from dataclasses import dataclass
from enum import IntEnum

from ._native import (
    DobotHandle,
    PoseData,
    PTPTargetData,
    PTPDeltaData,
    AlarmsData,
    SuctionStateData,
    PTPCommonParamsData,
    load_library,
    check,
)


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    r: float

    j1: float
    j2: float
    j3: float
    j4: float


class PinMode(IntEnum):
    DUMMY = 0
    DO = 1
    PWM = 2
    DI = 3
    ADC = 4


@dataclass(frozen=True)
class SuctionState:
    enabled: bool
    sucking: bool


@dataclass(frozen=True)
class PTPCommonParams:
    velocity_percent: float
    acceleration_percent: float


def _timeout(value):
    value = operator.index(value)

    maximum = (1 << (ct.sizeof(ct.c_int) * 8 - 1)) - 1

    if not 1 <= value <= maximum:
        raise ValueError("Invalid timeout")

    return value


def _pin(value):
    value = operator.index(value)

    if not 1 <= value <= 20:
        raise ValueError("Pin must be in range 1-20")

    return value


def _float32(value):
    result = ct.c_float(float(value)).value

    if not math.isfinite(result):
        raise ValueError("Expected finite float32 value")

    return result


class Dobot:
    def __init__(
        self,
        device="/dev/ttyUSB0",
        library_path=None
    ):
        self._lib = load_library(library_path)
        self._handle = DobotHandle()

        check(
            self._lib.nv_dobot_open(
                ct.byref(self._handle),
                os.fsencode(device)
            ),
            "Open robot"
        )

    # ========================================
    # Device management
    # ========================================

    def _require_open(self):
        if not self._handle:
            raise RuntimeError("Robot is not connected")

    def _call(self, operation, *args):
        self._require_open()

        function = getattr(
            self._lib,
            f"nv_dobot_{operation}"
        )

        check(
            function(self._handle, *args),
            operation
        )

    def close(self):
        if self._handle:
            check(
                self._lib.nv_dobot_close(
                    ct.byref(self._handle)
                ),
                "Close robot"
            )

    def __enter__(self):
        self._require_open()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        if exc_type is None:
            self.close()
        else:
            try:
                self.close()
            except OSError as error:
                if hasattr(exc_value, "add_note"):
                    exc_value.add_note(str(error))

        return False

    # ========================================
    # Pose and telemetry
    # ========================================

    def get_pose(self):
        pose = PoseData()

        self._call(
            "get_pose",
            ct.byref(pose)
        )

        return Pose(
            pose.x,
            pose.y,
            pose.z,
            pose.r,
            pose.j1,
            pose.j2,
            pose.j3,
            pose.j4
        )

    def get_queue_index(self):
        index = ct.c_uint64()

        self._call(
            "queue_get_index",
            ct.byref(index)
        )

        return index.value

    # ========================================
    # Motion API
    # ========================================

    def prepare_motion(self, timeout_ms=5000):
        self._call(
            "motion_prepare",
            _timeout(timeout_ms)
        )

    def home(self, timeout_ms=60000):
        self._call(
            "home",
            _timeout(timeout_ms)
        )

    def _move(self, mode, x, y, z, r, timeout_ms):
        target = PTPTargetData(
            _float32(x),
            _float32(y),
            _float32(z),
            _float32(r)
        )

        self._call(
            mode,
            ct.byref(target),
            _timeout(timeout_ms)
        )

    def movj(self, x, y, z, r, timeout_ms=60000):
        self._move(
            "movj", x, y, z, r, timeout_ms
        )

    def movl(self, x, y, z, r, timeout_ms=60000):
        self._move(
            "movl", x, y, z, r, timeout_ms
        )

    def jump(self, x, y, z, r, timeout_ms=60000):
        self._move(
            "jump", x, y, z, r, timeout_ms
        )

    def movl_relative(
        self, dx, dy, dz, dr, timeout_ms=60000
    ):
        delta = PTPDeltaData(
            _float32(dx),
            _float32(dy),
            _float32(dz),
            _float32(dr)
        )

        self._call(
            "movl_relative",
            ct.byref(delta),
            _timeout(timeout_ms)
        )

    # ========================================
    # Suction API
    # ========================================

    def suction_on(self):
        self._call("suction_on")

    def suction_off(self):
        self._call("suction_off")

    def suction_disable(self):
        self._call("suction_disable")

    def get_suction_state(self):
        state = SuctionStateData()

        self._call(
            "suction_get",
            ct.byref(state)
        )

        return SuctionState(
            bool(state.enabled),
            bool(state.sucking)
        )

    # ========================================
    # I/O API
    # ========================================

    def pin_mode(self, pin, mode):
        mode = PinMode(operator.index(mode))

        self._call(
            "pin_mode",
            _pin(pin),
            int(mode)
        )

    def digital_write(self, pin, value):
        value = operator.index(value)

        if value not in (0, 1):
            raise ValueError("Expected 0 or 1")

        self._call(
            "digital_write",
            _pin(pin),
            value
        )

    def analog_read(self, pin):
        value = ct.c_uint16()

        self._call(
            "analog_read",
            _pin(pin),
            ct.byref(value)
        )

        return value.value

    # ========================================
    # Alarm management
    # ========================================

    def get_alarms(self):
        alarms = AlarmsData()

        self._call(
            "get_alarms",
            ct.byref(alarms)
        )

        active = []

        for alarm_id in range(128):
            result = self._lib.nv_alarms_is_active(
                ct.byref(alarms),
                alarm_id
            )

            if result < 0:
                check(result, "Check alarm")

            if result == 1:
                active.append(alarm_id)

        return tuple(active)

    def clear_alarms(self):
        self._call("clear_alarms")

    # ========================================
    # PTP configuration
    # ========================================

    def get_ptp_common_params(self):
        params = PTPCommonParamsData()

        self._call(
            "ptp_get_common_params",
            ct.byref(params)
        )

        return PTPCommonParams(
            params.velocity_percent,
            params.acceleration_percent
        )

    def set_ptp_common_params(
        self, velocity, acceleration
    ):
        params = PTPCommonParamsData(
            _float32(velocity),
            _float32(acceleration)
        )

        self._call(
            "ptp_set_common_params",
            ct.byref(params)
        )
