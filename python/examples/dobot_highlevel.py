
import argparse
import sys
import time

from netivex import Dobot, PinMode


def confirm(message):
    print(message)

    return input("Type ANO to confirm: ") == "ANO"


def print_pose(pose):
    print(f"X = {pose.x:.3f} mm")
    print(f"Y = {pose.y:.3f} mm")
    print(f"Z = {pose.z:.3f} mm")
    print(f"R = {pose.r:.3f} deg")

    print(f"J1 = {pose.j1:.3f} deg")
    print(f"J2 = {pose.j2:.3f} deg")
    print(f"J3 = {pose.j3:.3f} deg")
    print(f"J4 = {pose.j4:.3f} deg")


def check_alarms(robot):
    alarms = robot.get_alarms()

    if alarms:
        raise RuntimeError(f"Active alarms: {alarms}")

    print("[OK] No active alarms")


def pose_matches(pose, target):
    actual = (pose.x, pose.y, pose.z, pose.r)

    return all(
        abs(a - b) <= 0.5
        for a, b in zip(actual, target)
    )


def test_motion(robot, mode, dz):
    start = robot.get_pose()
    check_alarms(robot)

    print("\n--- INITIAL POSE ---")
    print_pose(start)

    initial = (start.x, start.y, start.z, start.r)

    if mode != "home":
        params = robot.get_ptp_common_params()

        print(f"PTP parameters: {params}")

        if not (
            0 < params.velocity_percent <= 30
            and 0 < params.acceleration_percent <= 20
        ):
            raise RuntimeError("Unexpected PTP parameters")

        target = (
            start.x,
            start.y,
            start.z + dz,
            start.r
        )

        print(f"Target: {target}")

    if mode == "jump":
        print("Verify configured jump parameters and full path.")

    if not confirm(
        "Verify robot is stationary and workspace is clear.\n"
        "The existing queue will be cleared."
    ):
        return

    robot.prepare_motion()

    if not pose_matches(robot.get_pose(), initial):
        raise RuntimeError("Initial pose changed")

    if mode == "home":
        robot.home()

    elif mode == "movl":
        robot.movl(*target)

    elif mode == "movj":
        robot.movj(*target)

    elif mode == "jump":
        robot.jump(*target)

    elif mode == "relative":
        robot.movl_relative(0, 0, dz, 0)

    print("[OK] High-level motion completed")

    actual = robot.get_pose()

    print("\n--- FINAL POSE ---")
    print_pose(actual)

    if mode != "home":
        if not pose_matches(actual, target):
            raise RuntimeError("Target position mismatch")

        print("[OK] Target position verified")

    check_alarms(robot)


def test_suction(robot):
    state = robot.get_suction_state()

    print("Initial suction state:", state)

    if state.sucking:
        raise RuntimeError("Suction is already active")

    if not confirm("Verify suction cup is unloaded."):
        return

    try:
        robot.suction_on()

        state = robot.get_suction_state()
        print("ON:", state)

        if not state.enabled or not state.sucking:
            raise RuntimeError("Suction ON state mismatch")

        time.sleep(1)

        robot.suction_off()

        state = robot.get_suction_state()
        print("OFF:", state)

        if not state.enabled or state.sucking:
            raise RuntimeError("Suction OFF state mismatch")

    finally:
        robot.suction_disable()

    state = robot.get_suction_state()

    print("DISABLE:", state)

    if state.enabled or state.sucking:
        raise RuntimeError("Suction DISABLE state mismatch")

    print("[OK] Suction test completed")


def test_digital_output(robot):
    if not confirm("Verify EIO13 wiring and connected load."):
        return

    robot.pin_mode(13, PinMode.DO)

    try:
        robot.digital_write(13, 0)

        print("[OK] LOW")

        time.sleep(1)

        robot.digital_write(13, 1)

        print("[OK] HIGH")
        print("Measure output voltage now (10 seconds).")

        time.sleep(10)

    finally:
        robot.digital_write(13, 0)

    print("[OK] LOW")


def test_adc(robot):
    if not confirm(
        "Verify the resistor divider between EIO14 and EIO15."
    ):
        return

    robot.pin_mode(15, PinMode.ADC)
    robot.pin_mode(14, PinMode.DO)

    try:
        for level in (0, 1, 0):
            robot.digital_write(14, level)

            print(f"\n--- EIO14: {level} ---")

            for sample in range(5):
                time.sleep(1)

                value = robot.analog_read(15)

                print(f"Sample {sample + 1}: {value}")

    finally:
        robot.digital_write(14, 0)

    print("[OK] ADC test completed")


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("device")

    parser.add_argument(
        "mode",
        choices=[
            "pose",
            "home",
            "movj",
            "movl",
            "relative",
            "jump",
            "suction",
            "digital",
            "adc",
        ]
    )

    parser.add_argument(
        "--dz",
        type=float,
        choices=[-10.0, 10.0]
    )

    args = parser.parse_args()

    ptp_modes = ("movj", "movl", "relative", "jump")

    if args.mode in ptp_modes and args.dz is None:
        parser.error("PTP movement requires --dz")

    print("=== NETIVEX PYTHON HIGH-LEVEL TEST ===")

    try:
        with Dobot(args.device) as robot:

            if args.mode == "pose":
                print_pose(robot.get_pose())
                check_alarms(robot)

            elif args.mode == "suction":
                test_suction(robot)

            elif args.mode == "digital":
                test_digital_output(robot)

            elif args.mode == "adc":
                test_adc(robot)

            else:
                test_motion(robot, args.mode, args.dz)

    except (OSError, RuntimeError, ValueError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        print(
            "Operation failed. Verify physical robot state.",
            file=sys.stderr
        )

        return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
