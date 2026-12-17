#!/usr/bin/env python3
import sys
import select
import termios
import tty
import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory


HELP = """
Arm keyboard teleop (ROS 2 Jazzy) - arm_ws (rover/competition style)
--------------------------------------------------------------------
Toggle mode: m  (switch between FORWARD and INVERSE)

INVERSE / IK (Cartesian, target in base_link) [default]:
  w/s : +x / -x        a/d : +y / -y        r/f : +z / -z
  v/b : linear step - / +

FORWARD (joint control, joint_1..joint_4):
  1-4 : select joint   u/j : -/+ step       o/l : -/+ fast step
  [ / ] : prev/next joint
  ,/. : joint step - / +

GRIPPER (any mode):
  k/i : open/close     K/I : faster
  -/= : gripper step - / +

Other: Ctrl-C quit.
"""


# Geometry (must match URDF)
SHOULDER_HEIGHT = 0.15
UPPER_ARM = 0.30
FOREARM = 0.20
FINGER_OFFSET = 0.05
JOINT4_FIXED = 0.0


class ArmTeleopKeyboard(Node):
    def __init__(self):
        super().__init__("arm_teleop_keyboard")

        self.declare_parameter("mode", "cartesian")
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("arm_action", "/arm_controller/follow_joint_trajectory")
        self.declare_parameter("gripper_action", "/gripper_controller/follow_joint_trajectory")
        self.declare_parameter("joint_names", ["joint_1", "joint_2", "joint_3", "joint_4"])
        self.declare_parameter("gripper_joint_names", ["left_finger_joint", "right_finger_joint"])
        self.declare_parameter("linear_step", 0.02)
        self.declare_parameter("joint_step", 0.05)
        self.declare_parameter("joint_step_fast", 0.15)
        self.declare_parameter("gripper_step", 0.005)
        self.declare_parameter("gripper_step_fast", 0.01)
        self.declare_parameter("gripper_min", 0.0)
        self.declare_parameter("gripper_max", 0.03)
        self.declare_parameter("move_time", 0.5)

        self.mode = self.get_parameter("mode").value
        self.joint_names = list(self.get_parameter("joint_names").value)
        self.gripper_joint_names = list(self.get_parameter("gripper_joint_names").value)
        self.linear_step = float(self.get_parameter("linear_step").value)
        self.joint_step = float(self.get_parameter("joint_step").value)
        self.joint_step_fast = float(self.get_parameter("joint_step_fast").value)
        self.gripper_step = float(self.get_parameter("gripper_step").value)
        self.gripper_step_fast = float(self.get_parameter("gripper_step_fast").value)
        self.gripper_min = float(self.get_parameter("gripper_min").value)
        self.gripper_max = float(self.get_parameter("gripper_max").value)
        self.move_time = float(self.get_parameter("move_time").value)

        arm_action = self.get_parameter("arm_action").value
        gripper_action = self.get_parameter("gripper_action").value
        self._arm_client = ActionClient(self, FollowJointTrajectory, arm_action)
        self._gripper_client = ActionClient(self, FollowJointTrajectory, gripper_action)

        self._joint_positions = {jn: 0.0 for jn in self.joint_names + self.gripper_joint_names}
        self._have_js = False
        self._js_lock = threading.Lock()

        self.create_subscription(JointState, "/joint_states", self._cb_js, 10)

        self.cart_x = 0.35
        self.cart_y = 0.0
        self.cart_z = 0.20
        self.selected_joint = 0

        self.get_logger().info(HELP)
        self.get_logger().info(f"mode={self.mode} joint_step={self.joint_step} lin_step={self.linear_step} grip_step={self.gripper_step}")

    def _cb_js(self, msg: JointState):
        with self._js_lock:
            for i, name in enumerate(msg.name):
                if name in self._joint_positions and i < len(msg.position):
                    self._joint_positions[name] = float(msg.position[i])
            self._have_js = True

    def toggle_mode(self):
        self.mode = "cartesian" if self.mode == "joint" else "joint"
        self.get_logger().info(f"Switched to mode: {self.mode}")

    def _send_arm_joints(self, positions):
        if not self._arm_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().warn("arm_controller action server not available")
            return
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.joint_names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        sec = int(self.move_time)
        nsec = int((self.move_time - sec) * 1e9)
        pt.time_from_start.sec = sec
        pt.time_from_start.nanosec = nsec
        goal.trajectory.points = [pt]
        self._arm_client.send_goal_async(goal)

    def _send_gripper(self, val):
        val = max(self.gripper_min, min(self.gripper_max, float(val)))
        if not self._gripper_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().warn("gripper_controller action server not available")
            return
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.gripper_joint_names)
        pt = JointTrajectoryPoint()
        pt.positions = [val, val]
        sec = int(self.move_time)
        nsec = int((self.move_time - sec) * 1e9)
        pt.time_from_start.sec = sec
        pt.time_from_start.nanosec = nsec
        goal.trajectory.points = [pt]
        self._gripper_client.send_goal_async(goal)
        self.get_logger().info(f"gripper -> {val:.3f}")

    def _finger_ik(self, x, y, z):
        q1 = math.atan2(y, x)
        r_target = math.hypot(x, y)
        pitch = math.atan2(z - SHOULDER_HEIGHT, r_target) if r_target > 1e-6 else math.pi / 2
        for _ in range(15):
            if r_target > 1e-6:
                wx = x - FINGER_OFFSET * math.sin(pitch) * math.cos(q1)
                wy = y - FINGER_OFFSET * math.sin(pitch) * math.sin(q1)
            else:
                wx, wy = x, y
            wz = z - FINGER_OFFSET * math.cos(pitch)
            r = math.hypot(wx, wy)
            dz = wz - SHOULDER_HEIGHT
            D = (r * r + dz * dz - UPPER_ARM ** 2 - FOREARM ** 2) / (2.0 * UPPER_ARM * FOREARM)
            if D < -1.0 or D > 1.0:
                raise ValueError("Out of reach")
            q3 = math.acos(max(-1.0, min(1.0, D)))
            psi = math.atan2(r, dz)
            delta = math.atan2(FOREARM * math.sin(q3), UPPER_ARM + FOREARM * math.cos(q3))
            q2 = psi - delta
            pitch = q2 + q3
        return [q1, q2, q3, JOINT4_FIXED]

    def adjust_linear_step(self, delta):
        self.linear_step = max(0.001, round(self.linear_step + delta, 4))
        self.get_logger().info(f"linear_step = {self.linear_step:.4f}")

    def adjust_joint_step(self, delta):
        self.joint_step = max(0.01, round(self.joint_step + delta, 4))
        self.joint_step_fast = max(self.joint_step * 2.0, 0.02)
        self.get_logger().info(f"joint_step = {self.joint_step:.3f}, joint_step_fast = {self.joint_step_fast:.3f}")

    def adjust_gripper_step(self, delta):
        self.gripper_step = max(0.001, round(self.gripper_step + delta, 4))
        self.gripper_step_fast = max(self.gripper_step * 2.0, 0.002)
        self.get_logger().info(f"gripper_step = {self.gripper_step:.4f}, gripper_step_fast = {self.gripper_step_fast:.4f}")

    def do_cartesian_step(self, dx, dy, dz):
        self.cart_x += dx * self.linear_step
        self.cart_y += dy * self.linear_step
        self.cart_z += dz * self.linear_step
        try:
            q = self._finger_ik(self.cart_x, self.cart_y, self.cart_z)
            self.get_logger().info(f"cart=({self.cart_x:.3f},{self.cart_y:.3f},{self.cart_z:.3f})")
            self._send_arm_joints(q)
        except Exception as e:
            self.get_logger().warn(f"IK failed: {e}")

    def do_joint_step(self, delta):
        if not self.joint_names:
            return
        with self._js_lock:
            cur = [self._joint_positions.get(jn, 0.0) for jn in self.joint_names]
        idx = max(0, min(self.selected_joint, len(cur) - 1))
        cur[idx] += delta
        self._send_arm_joints(cur)

    def do_gripper_step(self, delta):
        with self._js_lock:
            # use left finger as reference
            cur = self._joint_positions.get(self.gripper_joint_names[0], 0.0) if self.gripper_joint_names else 0.0
        self._send_gripper(cur + delta)


def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    key = sys.stdin.read(1) if rlist else ""
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key



def main(args=None):
    if not sys.stdin.isatty():
        print("ERROR: arm_teleop_keyboard needs an interactive terminal (TTY).")
        print("Run it directly in a terminal, e.g.:")
        print("  ros2 run arm_teleop teleop_keyboard")
        print("Or run: ros2 launch arm_teleop teleop_only.launch.py (from an interactive shell)")
        return
    rclpy.init(args=args)
    node = ArmTeleopKeyboard()
    settings = termios.tcgetattr(sys.stdin)
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        while rclpy.ok():
            key = get_key(settings)
            if key == "m":
                node.toggle_mode()
            elif key == "k":
                node.do_gripper_step(+node.gripper_step)
            elif key == "K":
                node.do_gripper_step(+node.gripper_step_fast)
            elif key == "i":
                node.do_gripper_step(-node.gripper_step)
            elif key == "I":
                node.do_gripper_step(-node.gripper_step_fast)
            elif key == "v":
                node.adjust_linear_step(-0.005)
            elif key == "b":
                node.adjust_linear_step(+0.005)
            elif key == ",":
                node.adjust_joint_step(-0.01)
            elif key == ".":
                node.adjust_joint_step(+0.01)
            elif key == "-":
                node.adjust_gripper_step(-0.001)
            elif key == "=":
                node.adjust_gripper_step(+0.001)

            if node.mode == "cartesian":
                if key == "w":
                    node.do_cartesian_step(1, 0, 0)
                elif key == "s":
                    node.do_cartesian_step(-1, 0, 0)
                elif key == "a":
                    node.do_cartesian_step(0, 1, 0)
                elif key == "d":
                    node.do_cartesian_step(0, -1, 0)
                elif key == "r":
                    node.do_cartesian_step(0, 0, 1)
                elif key == "f":
                    node.do_cartesian_step(0, 0, -1)
            elif node.mode == "joint":
                if key in ["1", "2", "3", "4"]:
                    node.selected_joint = int(key) - 1
                    node.get_logger().info(f"Selected joint {node.selected_joint+1}: {node.joint_names[node.selected_joint]}")
                elif key == "u":
                    node.do_joint_step(-node.joint_step)
                elif key == "j":
                    node.do_joint_step(+node.joint_step)
                elif key == "o":
                    node.do_joint_step(-node.joint_step_fast)
                elif key == "l":
                    node.do_joint_step(+node.joint_step_fast)
                elif key == "[":
                    node.selected_joint = (node.selected_joint - 1) % max(1, len(node.joint_names))
                elif key == "]":
                    node.selected_joint = (node.selected_joint + 1) % max(1, len(node.joint_names))
            if key == "\x03":
                break
    finally:
        try:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
