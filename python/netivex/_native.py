
import ctypes as ct
import errno
import os

from pathlib import Path


DobotHandle = ct.c_void_p


class PoseData(ct.Structure):
    _fields_ = [
        ("x", ct.c_float),
        ("y", ct.c_float),
        ("z", ct.c_float),
        ("r", ct.c_float),
        ("j1", ct.c_float),
        ("j2", ct.c_float),
        ("j3", ct.c_float),
        ("j4", ct.c_float),
    ]


class PTPTargetData(ct.Structure):
    _fields_ = [
        ("x", ct.c_float),
        ("y", ct.c_float),
        ("z", ct.c_float),
        ("r", ct.c_float),
    ]


class PTPDeltaData(ct.Structure):
    _fields_ = [
        ("dx", ct.c_float),
        ("dy", ct.c_float),
        ("dz", ct.c_float),
        ("dr", ct.c_float),
    ]


class AlarmsData(ct.Structure):
    _fields_ = [
        ("bits", ct.c_uint8 * 16),
    ]


class SuctionStateData(ct.Structure):
    _fields_ = [
        ("enabled", ct.c_uint8),
        ("sucking", ct.c_uint8),
    ]


class PTPCommonParamsData(ct.Structure):
    _fields_ = [
        ("velocity_percent", ct.c_float),
        ("acceleration_percent", ct.c_float),
    ]


def load_library(path=None):
    if path is None:
        path = os.environ.get("NETIVEX_LIBRARY")

    if path is None:
        path = (
            Path(__file__).resolve().parents[2]
            / "build"
            / "libnetivex.so"
        )

    path = Path(path).expanduser().resolve()

    lib = ct.CDLL(str(path), use_errno=True)

    def bind(name, argtypes):
        function = getattr(lib, name)
        function.argtypes = argtypes
        function.restype = ct.c_int

    # Device API

    bind(
        "nv_dobot_open",
        [ct.POINTER(DobotHandle), ct.c_char_p]
    )

    bind(
        "nv_dobot_close",
        [ct.POINTER(DobotHandle)]
    )

    bind(
        "nv_dobot_get_pose",
        [DobotHandle, ct.POINTER(PoseData)]
    )

    # Motion API

    bind(
        "nv_dobot_motion_prepare",
        [DobotHandle, ct.c_int]
    )

    bind(
        "nv_dobot_home",
        [DobotHandle, ct.c_int]
    )

    for name in (
        "nv_dobot_movj",
        "nv_dobot_movl",
        "nv_dobot_jump",
    ):
        bind(
            name,
            [
                DobotHandle,
                ct.POINTER(PTPTargetData),
                ct.c_int
            ]
        )

    bind(
        "nv_dobot_movl_relative",
        [
            DobotHandle,
            ct.POINTER(PTPDeltaData),
            ct.c_int
        ]
    )

    # Suction API

    for name in (
        "nv_dobot_suction_on",
        "nv_dobot_suction_off",
        "nv_dobot_suction_disable",
    ):
        bind(name, [DobotHandle])

    bind(
        "nv_dobot_suction_get",
        [DobotHandle, ct.POINTER(SuctionStateData)]
    )

    # I/O API

    bind(
        "nv_dobot_pin_mode",
        [DobotHandle, ct.c_uint, ct.c_int]
    )

    bind(
        "nv_dobot_digital_write",
        [DobotHandle, ct.c_uint, ct.c_uint]
    )

    bind(
        "nv_dobot_analog_read",
        [DobotHandle, ct.c_uint, ct.POINTER(ct.c_uint16)]
    )

    # Diagnostics

    bind(
        "nv_dobot_get_alarms",
        [DobotHandle, ct.POINTER(AlarmsData)]
    )

    bind(
        "nv_alarms_is_active",
        [ct.POINTER(AlarmsData), ct.c_uint]
    )

    bind(
        "nv_dobot_clear_alarms",
        [DobotHandle]
    )

    bind(
        "nv_dobot_queue_get_index",
        [DobotHandle, ct.POINTER(ct.c_uint64)]
    )

    # PTP configuration

    bind(
        "nv_dobot_ptp_get_common_params",
        [DobotHandle, ct.POINTER(PTPCommonParamsData)]
    )

    bind(
        "nv_dobot_ptp_set_common_params",
        [DobotHandle, ct.POINTER(PTPCommonParamsData)]
    )

    return lib


def check(result, operation):
    if result != 0:
        error = ct.get_errno() or errno.EIO

        raise OSError(
            error,
            f"{operation}: {os.strerror(error)}"
        )
