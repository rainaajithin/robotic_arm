#!/usr/bin/env python3
"""Pick and place using joint moves computed from the arm geometry.

Arm model (found from measured poses; reproduces them exactly):
  joint_1 turns the arm left/right
  joint_2, joint_3 set the wrist position (upper arm 0.30 m, forearm 0.20 m,
      shoulder 0.15 m above the base) and also decide the gripper tilt
  joint_4 rolls the gripper about its own axis. At 0 the fingers are expected
      to open sideways (across the arm's direction), so they straddle the cube.

Usage (cube/place positions are finger x y in base_link, metres):
  ros2 run arm_tasks pick_and_place                       # defaults below
  ros2 run arm_tasks pick_and_place --cube 0.30 0.08      # cube elsewhere
  ros2 run arm_tasks pick_and_place --cube 0.30 0.08 --move-cube
        # --move-cube first teleports the Gazebo cube to that spot
  ros2 run arm_tasks pick_and_place --check-reach         # offline, no motion
  ros2 run arm_tasks pick_and_place --batch               # all TEST_POSITIONS
  ros2 run arm_tasks pick_and_place --batch --align-roll  # also roll gripper
"""

import argparse
import math
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.utilities import remove_ros_args
from pymoveit2 import MoveIt2

from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

# --------------------------------------------------
# ROBOT CONFIGURATION
# --------------------------------------------------

ARM_JOINT_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4"]
GRIPPER_JOINT_NAMES = ["left_finger_joint", "right_finger_joint"]

ARM_GROUP = "arm"

BASE_LINK = "base_link"
WRIST_LINK = "wrist_link"

GRIPPER_ACTION = "/gripper_controller/follow_joint_trajectory"

GRIPPER_OPEN = [0.03, 0.03]
GRIPPER_CLOSED = [0.006, 0.006]   # must be below half the cube width

START_JOINTS = [0.0, 0.0, 0.0, 0.0]

# Arm geometry
UPPER_ARM = 0.30
FOREARM = 0.20
SHOULDER_HEIGHT = 0.15

# Roll of the gripper. 0 = fingers open across the arm direction.
# If the fingers end up on the front/back of the cube instead of its sides,
# try math.pi / 2 or -math.pi / 2.
JOINT_4 = 0.0

# When the arm turns by joint_1 the fingers turn with it, but the cube does
# not. With --align-roll, joint_4 adds ROLL_SIGN * joint_1 to cancel that, so
# the fingers stay parallel to the cube faces. Flip ROLL_SIGN to +1.0 if the
# fingers rotate the wrong way.
ALIGN_ROLL = False
ROLL_SIGN = -1.0

# Distance from the wrist link origin to the fingers, along the gripper axis.
FINGER_OFFSET = 0.05

# Default positions (finger x, y in base_link).
CUBE_XY = (0.35, 0.0)
PLACE_XY = (0.30, 0.18)

# Finger-origin heights: high above the cube, then down to the grasp height.
DESCENT_STEPS = [0.16, 0.12, 0.085, 0.05]

# Positions used by --batch. Start on the arm's centre line (y = 0), then try
# sideways positions. Keep them away from PLACE_XY.
TEST_POSITIONS = [
    (0.35, 0.00),
    (0.30, 0.00),
    (0.40, 0.00),
    (0.35, 0.06),
    (0.35, -0.06),
    (0.32, 0.10),
    (0.32, -0.10),
]

# Time the gripper takes to open (seconds), and to close. Closing is slower
# so the fingers press on the cube gently instead of knocking it.
GRIPPER_MOVE_TIME = 2
GRIPPER_CLOSE_TIME = 4

# Manual aids, both off for a fully automatic run (flags --jog / --confirm).
JOG_ENABLED = False              # True = nudge fingers by hand before closing
CONFIRM_BEFORE_CLOSE = False     # True = wait for Enter before closing

# After closing, fingers that stopped at (or below) GRIPPER_CLOSED + this
# margin closed on nothing, so the lift is aborted.
GRASP_DETECT_MARGIN = 0.002

# --------------------------------------------------
# GAZEBO CUBE TELEPORT (used by --move-cube and --batch)
# --------------------------------------------------

GZ_COMMAND = "gz"               # use "ign" for Gazebo Fortress / Citadel
GZ_WORLD = "empty"            # world name (see the Entity Tree)
GZ_CUBE_MODEL = "cube_big"          # cube model name (see the Entity Tree)
CUBE_CENTER_Z = 0.025           # half of the 5 cm cube, if it rests on the ground
BASE_IN_WORLD = (0.0, 0.0)      # base_link x, y in the Gazebo world frame


# --------------------------------------------------
# GEOMETRY
# --------------------------------------------------

def wrist_ik(x, y, z):
    """Joint values that put the wrist link origin at (x, y, z)."""
    q1 = math.atan2(y, x)
    reach = math.hypot(x, y)
    dz = z - SHOULDER_HEIGHT

    cos_q3 = (
        reach * reach + dz * dz - UPPER_ARM ** 2 - FOREARM ** 2
    ) / (2.0 * UPPER_ARM * FOREARM)
    if abs(cos_q3) > 1.0:
        raise ValueError(f"Point ({x:.3f}, {y:.3f}, {z:.3f}) is out of reach")

    q3 = math.acos(cos_q3)
    psi = math.atan2(reach, dz)
    delta = math.atan2(
        FOREARM * math.sin(q3), UPPER_ARM + FOREARM * math.cos(q3)
    )

    q4 = JOINT_4
    if ALIGN_ROLL:
        q4 += ROLL_SIGN * q1
    return [q1, psi - delta, q3, q4]


def finger_ik(x, y, z):
    """Joint values that put the fingers (not the wrist) at (x, y, z).

    The gripper points along the direction set by joint_1, 2 and 3, so the
    wrist is moved back from the target by FINGER_OFFSET along that axis.
    """
    wx, wy, wz = x, y, z
    joints = None
    for _ in range(20):
        joints = wrist_ik(wx, wy, wz)
        pitch = joints[1] + joints[2]
        wx = x - FINGER_OFFSET * math.sin(pitch) * math.cos(joints[0])
        wy = y - FINGER_OFFSET * math.sin(pitch) * math.sin(joints[0])
        wz = z - FINGER_OFFSET * math.cos(pitch)
    return joints, (wx, wy, wz)


def check_reachable(xy):
    """Raise ValueError if any descent height at xy is out of reach."""
    for z in DESCENT_STEPS:
        finger_ik(xy[0], xy[1], z)


def check_reach_report():
    """Offline check: which (x, y) can the arm reach at every descent height?

    Prints the joint values at the grasp height so they can be compared with
    the joint limits in the URDF.
    """
    xs = [round(0.15 + 0.05 * i, 2) for i in range(8)]       # 0.15 .. 0.50
    ys = [round(-0.25 + 0.05 * i, 2) for i in range(11)]     # -0.25 .. 0.25

    print("\nReachability at all descent heights "
          f"{DESCENT_STEPS} (x down, y across):")
    print("  x\\y  " + " ".join(f"{y:6.2f}" for y in ys))
    rows = []
    for x in xs:
        cells = []
        for y in ys:
            try:
                check_reachable((x, y))
                joints, wrist = finger_ik(x, y, DESCENT_STEPS[-1])
                rows.append((x, y, joints, wrist))
                cells.append("    OK")
            except ValueError:
                cells.append("    --")
        print(f"  {x:4.2f} " + " ".join(cells))

    print("\nJoint values at the grasp height "
          f"z={DESCENT_STEPS[-1]} (degrees; compare with the URDF limits):")
    print("    x      y      q1      q2      q3      q4   wrist_z")
    for x, y, j, w in rows:
        print(
            f"  {x:4.2f}  {y:5.2f}  "
            + "  ".join(f"{math.degrees(v):6.1f}" for v in j)
            + f"   {w[2]:6.3f}"
        )
    print("\nOK = geometrically reachable. It does NOT check joint limits or "
          "collisions, so also compare the joint columns with the URDF.\n")


# --------------------------------------------------
# GRIPPER
# --------------------------------------------------

class Gripper:
    """Drives the gripper directly through its trajectory action server.

    The node is already spun by a background executor, so futures are polled
    instead of calling rclpy.spin_until_future_complete (which would conflict).
    """

    def __init__(self, node):
        self.node = node
        self.client = ActionClient(node, FollowJointTrajectory, GRIPPER_ACTION)
        self.finger_positions = {}
        node.create_subscription(JointState, "/joint_states", self._on_joints, 10)

    def _on_joints(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name in GRIPPER_JOINT_NAMES:
                self.finger_positions[name] = pos

    def _wait(self, future, timeout, what):
        start = time.time()
        while not future.done():
            if time.time() - start > timeout:
                raise RuntimeError(f"Timed out waiting for {what}")
            time.sleep(0.02)
        return future.result()

    def move(self, target, description, duration=GRIPPER_MOVE_TIME):
        log = self.node.get_logger()
        log.info(f"{description}: target positions {target}")

        if not self.client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("Gripper controller action server unavailable")

        point = JointTrajectoryPoint()
        point.positions = list(target)
        point.time_from_start.sec = int(duration)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = GRIPPER_JOINT_NAMES
        goal.trajectory.points = [point]

        goal_handle = self._wait(
            self.client.send_goal_async(goal), 5.0, "gripper goal acceptance"
        )
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("Gripper command was rejected")

        result = self._wait(
            goal_handle.get_result_async(),
            duration + 10.0,
            "gripper result",
        )
        if result.result.error_code != 0:
            raise RuntimeError(
                f"Gripper motion failed: {description} "
                f"(error {result.result.error_code}: {result.result.error_string})"
            )

        time.sleep(0.5)
        log.info(f"Completed: {description}")

    def open(self):
        self.move(GRIPPER_OPEN, "Opening gripper")

    def close(self):
        """Close on the cube. Returns True if something is held between the
        fingers, False if they closed fully (missed the cube)."""
        log = self.node.get_logger()
        try:
            self.move(GRIPPER_CLOSED, "Closing gripper", GRIPPER_CLOSE_TIME)
        except RuntimeError as error:
            # A blocked finger can make the controller report a tolerance
            # error even though it is pressing on the cube; judge by position.
            log.warn(f"Gripper reported: {error}")

        time.sleep(1.0)
        log.info(
            f"Finger positions after close: {self.finger_positions} "
            f"(commanded {GRIPPER_CLOSED})"
        )

        positions = [
            self.finger_positions.get(name) for name in GRIPPER_JOINT_NAMES
        ]
        if any(p is None for p in positions):
            log.warn("No finger positions on /joint_states; cannot verify grasp")
            return True

        held = any(
            p > c + GRASP_DETECT_MARGIN
            for p, c in zip(positions, GRIPPER_CLOSED)
        )
        return held


# --------------------------------------------------
# GAZEBO HELPER
# --------------------------------------------------

def teleport_cube(node, xy, world=GZ_WORLD, model=GZ_CUBE_MODEL):
    """Put the Gazebo cube at base_link position xy (upright, yaw 0)."""
    wx = xy[0] + BASE_IN_WORLD[0]
    wy = xy[1] + BASE_IN_WORLD[1]
    request = (
        f'name: "{model}", '
        f"position: {{x: {wx}, y: {wy}, z: {CUBE_CENTER_Z}}}, "
        "orientation: {x: 0, y: 0, z: 0, w: 1}"
    )
    command = [
        GZ_COMMAND, "service", "-s", f"/world/{world}/set_pose",
        "--reqtype", "gz.msgs.Pose",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "3000",
        "--req", request,
    ]
    node.get_logger().info(f"Moving cube to ({xy[0]:.3f}, {xy[1]:.3f})")
    try:
        done = subprocess.run(command, capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise RuntimeError(f"Could not run '{GZ_COMMAND}': {error}")

    if done.returncode != 0 or "true" not in done.stdout.lower():
        raise RuntimeError(
            "Could not move the cube. Check the world and model names "
            f"({world}/{model}) and that the world has the UserCommands "
            f"plugin. Output: {done.stdout.strip()} {done.stderr.strip()}"
        )
    time.sleep(1.0)   # let the cube settle


# --------------------------------------------------
# ARM MOTION HELPERS
# --------------------------------------------------

def move_to_joints(node, arm, positions, description):
    node.get_logger().info(f"Moving: {description}")

    arm.move_to_configuration(joint_positions=positions)

    if not arm.wait_until_executed():
        raise RuntimeError(f"Joint motion failed: {description}")

    node.get_logger().info(f"Completed: {description}")
    time.sleep(0.5)


def move_fingers_to(node, arm, x, y, z, description):
    joints, wrist = finger_ik(x, y, z)
    node.get_logger().info(
        f"Wrist target ({wrist[0]:.3f}, {wrist[1]:.3f}, {wrist[2]:.3f})"
    )
    move_to_joints(node, arm, joints, description)


def lower(node, arm, xy, label):
    for z in DESCENT_STEPS:
        move_fingers_to(node, arm, xy[0], xy[1], z, f"{label}: z={z}")


def raise_up(node, arm, xy, label):
    for z in reversed(DESCENT_STEPS):
        move_fingers_to(node, arm, xy[0], xy[1], z, f"{label}: z={z}")


# --------------------------------------------------
# MAIN PICK-AND-PLACE TASK
# --------------------------------------------------

def pick_and_place(node, arm, gripper, cube_xy, place_xy):
    # Refuse before moving anything if a position cannot be reached.
    check_reachable(cube_xy)
    check_reachable(place_xy)

    move_to_joints(node, arm, START_JOINTS, "Starting configuration")
    gripper.open()

    lower(node, arm, cube_xy, "Lower around cube")

    x, y, z = cube_xy[0], cube_xy[1], DESCENT_STEPS[-1]

    if JOG_ENABLED:
        print(
            "\nJog the fingers until the cube is BETWEEN them.\n"
            "Type 'dx dy dz' in metres (e.g. '0.03 0 0' moves outward 3 cm).\n"
            "Press Enter with no input when done.\n"
        )
        while True:
            line = input("jog> ").strip()
            if not line:
                break
            try:
                dx, dy, dz = (float(v) for v in line.split())
                move_fingers_to(node, arm, x + dx, y + dy, z + dz, f"Jog {line}")
                x, y, z = x + dx, y + dy, z + dz
            except Exception as error:
                print(f"Could not jog: {error}")

    if CONFIRM_BEFORE_CLOSE:
        input("Fingers on both sides of the cube? Press Enter to close...")

    off_x, off_y = x - cube_xy[0], y - cube_xy[1]
    pick_xy = (x, y)
    drop_xy = (place_xy[0] + off_x, place_xy[1] + off_y)

    if not gripper.close():
        gripper.open()
        raise RuntimeError(
            "Gripper closed fully: the cube is not between the fingers "
            "(or GRIPPER_CLOSED is below the cube's half-width). Aborting lift."
        )
    node.get_logger().info("Cube is held between the fingers")
    time.sleep(1.0)

    raise_up(node, arm, pick_xy, "Lift cube")
    move_fingers_to(
        node, arm, drop_xy[0], drop_xy[1], DESCENT_STEPS[0], "Carry to place"
    )
    lower(node, arm, drop_xy, "Lower cube")

    gripper.open()
    time.sleep(0.5)

    raise_up(node, arm, drop_xy, "Retract")
    node.get_logger().info("Pick-and-place sequence completed")


def run_batch(node, arm, gripper, place_xy, world, model):
    """Try every position in TEST_POSITIONS and print a summary table."""
    results = []
    for xy in TEST_POSITIONS:
        node.get_logger().info(f"===== Trial: cube at {xy} =====")
        try:
            check_reachable(xy)
            move_to_joints(node, arm, START_JOINTS, "Home before trial")
            gripper.open()
            teleport_cube(node, xy, world, model)
            pick_and_place(node, arm, gripper, xy, place_xy)
            results.append((xy, "OK"))
        except Exception as error:
            node.get_logger().error(f"Trial failed at {xy}: {error}")
            results.append((xy, f"FAILED: {error}"))
            try:
                gripper.open()
            except Exception:
                pass

    passed = sum(1 for _, status in results if status == "OK")
    print("\n==== Batch summary ====")
    for xy, status in results:
        print(f"  ({xy[0]:.2f}, {xy[1]:.2f})  {status}")
    print(f"  {passed}/{len(results)} completed")
    print("  'OK' means the grasp was detected and the sequence finished.\n"
          "  Check in Gazebo that the cube really ended up at the place spot.\n")


# --------------------------------------------------
# ENTRY POINT
# --------------------------------------------------

def parse_args(argv):
    parser = argparse.ArgumentParser(description="Arm pick and place")
    parser.add_argument("--cube", nargs=2, type=float, metavar=("X", "Y"),
                        default=list(CUBE_XY),
                        help="finger x y over the cube (base_link, metres)")
    parser.add_argument("--place", nargs=2, type=float, metavar=("X", "Y"),
                        default=list(PLACE_XY),
                        help="finger x y where the cube is released")
    parser.add_argument("--move-cube", action="store_true",
                        help="teleport the Gazebo cube to --cube first")
    parser.add_argument("--batch", action="store_true",
                        help="run all TEST_POSITIONS and print a summary")
    parser.add_argument("--check-reach", action="store_true",
                        help="print which positions are reachable, then exit")
    parser.add_argument("--align-roll", action="store_true",
                        help="roll the gripper to cancel joint_1 rotation")
    parser.add_argument("--jog", action="store_true",
                        help="allow manual nudging before closing")
    parser.add_argument("--confirm", action="store_true",
                        help="wait for Enter before closing the gripper")
    parser.add_argument("--world", default=GZ_WORLD)
    parser.add_argument("--cube-model", default=GZ_CUBE_MODEL)
    return parser.parse_args(argv)


def main(args=None):
    global ALIGN_ROLL, JOG_ENABLED, CONFIRM_BEFORE_CLOSE

    argv = remove_ros_args(args if args is not None else sys.argv)[1:]
    options = parse_args(argv)

    ALIGN_ROLL = ALIGN_ROLL or options.align_roll
    JOG_ENABLED = JOG_ENABLED or options.jog
    CONFIRM_BEFORE_CLOSE = CONFIRM_BEFORE_CLOSE or options.confirm

    if options.check_reach:
        check_reach_report()
        return

    cube_xy = tuple(options.cube)
    place_xy = tuple(options.place)

    rclpy.init(args=args)

    node = rclpy.create_node("pick_and_place")

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    executor_thread = threading.Thread(target=executor.spin, daemon=True)
    executor_thread.start()

    try:
        arm = MoveIt2(
            node=node,
            joint_names=ARM_JOINT_NAMES,
            base_link_name=BASE_LINK,
            end_effector_name=WRIST_LINK,
            group_name=ARM_GROUP,
        )
        arm.max_velocity = 0.3
        arm.max_acceleration = 0.3

        gripper = Gripper(node)

        if options.batch:
            run_batch(node, arm, gripper, place_xy,
                      options.world, options.cube_model)
        else:
            if options.move_cube:
                teleport_cube(node, cube_xy, options.world, options.cube_model)
            pick_and_place(node, arm, gripper, cube_xy, place_xy)

    except Exception as error:
        node.get_logger().error(f"Stopped: {error}")

    finally:
        executor.shutdown()
        executor_thread.join(timeout=2.0)
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
