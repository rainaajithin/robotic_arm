#!/usr/bin/env python3
"""Pick and place using joint moves computed from the arm geometry.

Arm model (found from measured poses; reproduces them exactly):
  joint_1 turns the arm left/right
  joint_2, joint_3 set the wrist position (upper arm 0.30 m, forearm 0.20 m,
      shoulder 0.15 m above the base) and also decide the gripper tilt
  joint_4 rolls the gripper about its own axis. At 0 the fingers open
      sideways (across the arm's direction), so they straddle the cube.

Usage:
  # Jog by hand once and note the correction it prints:
  ros2 run arm_tasks pick_and_place --ros-args -p jog:=true

  # Then run automatically with that correction:
  ros2 run arm_tasks pick_and_place --ros-args -p dx:=0.03 -p dy:=0.0 -p dz:=0.0
"""

import math
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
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
JOINT_4 = 0.0

# Distance from the wrist link origin to the fingers, along the gripper axis.
FINGER_OFFSET = 0.05

# Where the fingers should be (finger-origin x, y), in base_link.
CUBE_XY = (0.35, 0.0)
PLACE_XY = (0.30, 0.18)

# Finger-origin heights: high above the cube, then down to the grasp height.
DESCENT_STEPS = [0.16, 0.12, 0.085, 0.05]

# Time the gripper takes to open/close (seconds).
GRIPPER_MOVE_TIME = 2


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
    return [q1, psi - delta, q3, JOINT_4]


def finger_ik(x, y, z):
    """Joint values that put the fingers (not the wrist) at (x, y, z)."""
    wx, wy, wz = x, y, z
    joints = None
    for _ in range(20):
        joints = wrist_ik(wx, wy, wz)
        pitch = joints[1] + joints[2]
        wx = x - FINGER_OFFSET * math.sin(pitch) * math.cos(joints[0])
        wy = y - FINGER_OFFSET * math.sin(pitch) * math.sin(joints[0])
        wz = z - FINGER_OFFSET * math.cos(pitch)
    return joints, (wx, wy, wz)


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

    def move(self, target, description):
        log = self.node.get_logger()
        log.info(f"{description}: target positions {target}")

        if not self.client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("Gripper controller action server unavailable")

        point = JointTrajectoryPoint()
        point.positions = list(target)
        point.time_from_start.sec = GRIPPER_MOVE_TIME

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
            GRIPPER_MOVE_TIME + 10.0,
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
        self.move(GRIPPER_CLOSED, "Closing gripper")
        # Stopping near the cube's half-width means they are gripping it.
        # Reaching GRIPPER_CLOSED means they closed on nothing.
        self.node.get_logger().info(
            f"Finger positions after close: {self.finger_positions} "
            f"(commanded {GRIPPER_CLOSED})"
        )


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


def lower(node, arm, xy, label, steps=None):
    for z in (steps or DESCENT_STEPS):
        move_fingers_to(node, arm, xy[0], xy[1], z, f"{label}: z={z:.3f}")


def raise_up(node, arm, xy, label):
    for z in reversed(DESCENT_STEPS):
        move_fingers_to(node, arm, xy[0], xy[1], z, f"{label}: z={z:.3f}")


# --------------------------------------------------
# MAIN PICK-AND-PLACE TASK
# --------------------------------------------------

def jog_by_hand(node, arm, start_xy):
    """Move the fingers by typed offsets until the cube is between them."""
    x, y, z = start_xy[0], start_xy[1], DESCENT_STEPS[-1]
    print(
        "\nJog the fingers until the cube is BETWEEN them.\n"
        "Type 'dx dy dz' in metres (e.g. '0.03 0 0' moves outward 3 cm,\n"
        "'0 0.01 0' moves left 1 cm, '0 0 -0.01' moves down 1 cm).\n"
        "Press Enter with no input when the cube is between the fingers.\n"
    )
    while True:
        line = input("jog> ").strip()
        if not line:
            break
        try:
            jx, jy, jz = (float(v) for v in line.split())
            move_fingers_to(node, arm, x + jx, y + jy, z + jz, f"Jog {line}")
            x, y, z = x + jx, y + jy, z + jz
        except Exception as error:
            print(f"Could not jog: {error}")
    return x, y, z


def pick_and_place(node, arm, gripper):
    node.declare_parameter("cube_x", CUBE_XY[0])
    node.declare_parameter("cube_y", CUBE_XY[1])
    node.declare_parameter("jog", False)
    node.declare_parameter("settle", 2.0)
    # Grasp correction in metres (what the jog printed):
    #   dx + = away from the base, dy + = left, dz + = up
    node.declare_parameter("dx", 0.0)
    node.declare_parameter("dy", 0.0)
    node.declare_parameter("dz", 0.0)

    cube_xy = (
        node.get_parameter("cube_x").value,
        node.get_parameter("cube_y").value,
    )
    dx = node.get_parameter("dx").value
    dy = node.get_parameter("dy").value
    dz = node.get_parameter("dz").value
    log = node.get_logger()

    move_to_joints(node, arm, START_JOINTS, "Starting configuration")
    gripper.open()

    if node.get_parameter("jog").value:
        lower(node, arm, cube_xy, "Lower around cube")
        x, y, z = jog_by_hand(node, arm, cube_xy)
        dx, dy, dz = x - cube_xy[0], y - cube_xy[1], z - DESCENT_STEPS[-1]
        pick_xy = (x, y)
        log.info(
            f"Grasp correction found. To repeat without jogging, run with: "
            f"-p dx:={dx:.3f} -p dy:={dy:.3f} -p dz:={dz:.3f}"
        )
    else:
        pick_xy = (cube_xy[0] + dx, cube_xy[1] + dy)
        steps = list(DESCENT_STEPS)
        steps[-1] += dz
        log.info(f"Grasp correction dx={dx}, dy={dy}, dz={dz}")
        lower(node, arm, pick_xy, "Lower around cube", steps)
        settle = node.get_parameter("settle").value
        log.info(f"Settling for {settle:.1f} s")
        time.sleep(settle)

    # The same x/y correction is applied to the place position.
    place_xy = (PLACE_XY[0] + dx, PLACE_XY[1] + dy)

    gripper.close()
    time.sleep(1.0)

    raise_up(node, arm, pick_xy, "Lift cube")
    move_fingers_to(
        node, arm, place_xy[0], place_xy[1], DESCENT_STEPS[0], "Carry to place"
    )
    lower(node, arm, place_xy, "Lower cube")

    gripper.open()
    time.sleep(0.5)

    raise_up(node, arm, place_xy, "Retract")
    log.info("Pick-and-place sequence completed")


def main(args=None):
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

        pick_and_place(node, arm, gripper)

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