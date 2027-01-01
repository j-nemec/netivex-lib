import argparse
import math
import sys
import time

from netivex import Dobot


def main():
    parser = argparse.ArgumentParser(
        description="Netivex Pick and Place"
    )

    parser.add_argument("device")
    parser.add_argument("--pick", nargs=3, type=float, required=True)
    parser.add_argument("--place", nargs=3, type=float, required=True)
    parser.add_argument("--travel-z", type=float, required=True)

    args = parser.parse_args()

    ax, ay, az = args.pick
    bx, by, bz = args.place
    safe_z = args.travel_z

    if not all(math.isfinite(v) for v in [ax, ay, az,
                                          bx, by, bz, safe_z]):
        parser.error("Coordinates must be finite.")

    try:
        with Dobot(args.device) as robot:

            pose = robot.get_pose()
            r = pose.r

            if robot.get_alarms():
                raise RuntimeError("Active robot alarms.")

            if robot.get_suction_state().sucking:
                raise RuntimeError("Suction already active.")

            if safe_z < pose.z or safe_z <= max(az, bz):
                raise ValueError("Invalid travel height.")

            print("=== NETIVEX PICK AND PLACE ===")
            print("Initial pose:", pose)
            print("Pick:", args.pick)
            print("Place:", args.place)
            print("Travel Z:", safe_z)
            print("PTP:", robot.get_ptp_common_params())

            print("Verify the complete motion path and workspace.")
            print("The existing command queue will be cleared.")

            if input("Type ANO to confirm: ").strip() != "ANO":
                return 0

            robot.prepare_motion()

            # 1. Raise the robot
            robot.movl(pose.x, pose.y, safe_z, r)

            # 2. Move above object A
            robot.movl(ax, ay, safe_z, r)

            # 3. Pick up the object
            robot.movl(ax, ay, az, r)
            robot.suction_on()
            time.sleep(0.5)

            # 4. Lift the object
            robot.movl(ax, ay, safe_z, r)

            # Verify physical grip before transfer
            if input("Object held securely? ANO: ").strip() != "ANO":
                raise RuntimeError("Transfer cancelled.")

            # 5. Transfer to B
            robot.movl(bx, by, safe_z, r)

            # 6. Place the object
            robot.movl(bx, by, bz, r)
            robot.suction_off()
            time.sleep(0.5)
            robot.suction_disable()

            # 7. Raise the robot
            robot.movl(bx, by, safe_z, r)

            print("[OK] Pick and place completed")
            print("Final pose:", robot.get_pose())

            return 0

    except (OSError, ValueError, RuntimeError, KeyboardInterrupt) as exc:
        print("Operation interrupted:", exc, file=sys.stderr)
        print("Inspect robot and payload before continuing.",
              file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
