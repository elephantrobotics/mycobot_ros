#!/usr/bin/env python3
"""Verify the seeded joint angles and link geometry before announcing readiness."""

import math
import time
import xml.etree.ElementTree as ET

from pro630_configuration import configure_node
from pro630_startup_ground import compose, origin

import pro630_ros1 as ros
import rospy
import yaml
from gazebo_msgs.msg import LinkStates
from pro630_ros1 import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty


MODEL_PREFIX = "mycobotpro630::"
MAX_ANCHOR_ERROR_M = 0.005
STABLE_POSE_SEC = 0.5
MAX_FEEDBACK_AGE_SEC = 0.2


def joint_anchors(description):
    joints = ET.fromstring(description).findall("joint")
    fixed = {joint.find("child").get("link"): joint for joint in joints
             if joint.get("type") == "fixed"}
    anchors = []
    for joint in joints:
        if joint.get("type") not in ("revolute", "continuous"):
            continue
        parent = joint.find("parent").get("link")
        transform = origin(joint)
        # Gazebo merges rigid gripper links into the nearest moving ancestor.
        while parent != "base" and parent in fixed:
            mount = fixed[parent]
            transform = compose(origin(mount), transform)
            parent = mount.find("parent").get("link")
        anchors.append((parent, joint.find("child").get("link"), transform[1]))
    if not anchors:
        raise ValueError("Gazebo startup model has no joint anchors.")
    return anchors


class InitialPoseVerifier(Node):
    def __init__(self):
        super().__init__("pro630_initial_pose_verifier")
        configure_node(self)
        self.declare_parameter("expected_file", "")
        self.declare_parameter("tolerance_rad", 0.01)
        self.declare_parameter("timeout_sec", 20.0)
        self.expected_file = str(self.get_parameter("expected_file").value)
        self.tolerance = max(1.0e-6, float(self.get_parameter("tolerance_rad").value))
        self.deadline = time.monotonic() + max(
            1.0, float(self.get_parameter("timeout_sec").value)
        )
        self.success = False
        self.failure_reason = ""
        self._first_complete_feedback_time = None
        self._joint_match_at = None
        self._links_match_at = None
        self._stable_since = None
        self._max_joint_error = 0.0
        self._anchors = joint_anchors(rospy.get_param("/gazebo_spawn/robot_description"))
        self._link_names = {name for parent, child, _ in self._anchors for name in (parent, child)}

        with open(self.expected_file, "r", encoding="utf-8") as handle:
            document = yaml.safe_load(handle)
        initial = document["initial_positions"]
        self.expected = [float(initial[name]) for name in self.command_joints]
        if not all(math.isfinite(value) for value in self.expected):
            raise ValueError("Expected initial pose contains a non-finite value.")

        self.pause_client = self.create_client(Empty, "/gazebo/pause_physics")
        self.create_subscription(JointState, "/joint_states", self._joint_state_cb, 1)
        self.create_subscription(LinkStates, "/gazebo/link_states", self._link_state_cb, 1)
        self.create_timer(0.05, self._timer_cb)
        self.get_logger().info(
            f"Verifying Gazebo startup pose against {self.expected_file}."
        )

    def _timer_cb(self):
        if self.success or self.failure_reason:
            return
        now = time.monotonic()
        if now >= self.deadline:
            self._fail_and_pause("Timed out waiting for a stable Gazebo joint and link pose.")
            return
        if any(stamp is None or now - stamp > MAX_FEEDBACK_AGE_SEC
               for stamp in (self._joint_match_at, self._links_match_at)):
            self._stable_since = None
        elif self._stable_since is None:
            self._stable_since = now
        elif now - self._stable_since >= STABLE_POSE_SEC:
            self.success = True
            self.get_logger().info(
                f"Gazebo startup joint and link pose verified; "
                f"maximum joint error {self._max_joint_error:.6f} rad."
            )

    def _joint_state_cb(self, msg):
        if self.success or self.failure_reason:
            return
        values = dict(zip(msg.name, msg.position))
        if not all(name in values for name in self.command_joints):
            return
        actual = [float(values[name]) for name in self.command_joints]
        if not all(math.isfinite(value) for value in actual):
            self._fail_and_pause("Gazebo joint feedback contains NaN or infinity.")
            return
        errors = [abs(a - b) for a, b in zip(actual, self.expected)]
        worst_index = max(range(len(errors)), key=errors.__getitem__)
        now = time.monotonic()
        if errors[worst_index] > self.tolerance:
            self._joint_match_at = self._stable_since = None
            if self._first_complete_feedback_time is None:
                self._first_complete_feedback_time = now
                return
            # Give gazebo_ros_control one second to publish its seeded state.
            # Do not leave a badly initialized physical model running until the
            # overall timeout expires.
            if now - self._first_complete_feedback_time >= 1.0:
                self._fail_and_pause(
                    f"Gazebo startup pose mismatch: {self.command_joints[worst_index]} error "
                    f"is {errors[worst_index]:.6f} rad (limit {self.tolerance:.6f})."
                )
            return
        self._first_complete_feedback_time = None
        self._joint_match_at = now
        self._max_joint_error = errors[worst_index]

    def _link_state_cb(self, msg):
        if self.success or self.failure_reason:
            return
        poses = {name[len(MODEL_PREFIX):]: pose for name, pose in zip(msg.name, msg.pose)
                 if name.startswith(MODEL_PREFIX)}
        if not self._link_names.issubset(poses):
            self._links_match_at = self._stable_since = None
            return
        positions, rotations = {}, {}
        for name in sorted(self._link_names):
            pose = poses[name]
            p, q = pose.position, pose.orientation
            position, quaternion = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
            if (not all(math.isfinite(v) for v in position + quaternion)
                    or not 0.99 <= math.hypot(*quaternion) <= 1.01):
                self._fail_and_pause(f"Gazebo startup link pose is invalid: {name}.")
                return
            positions[name] = position
            rotations[name] = Rotation.from_quat(quaternion)
        for parent, child, offset in self._anchors:
            anchor = tuple(a + b for a, b in zip(positions[parent], rotations[parent].apply(offset)))
            gap = math.dist(anchor, positions[child])
            if gap > MAX_ANCHOR_ERROR_M:
                self._fail_and_pause(f"Gazebo startup link separation: {parent} / {child} "
                                     f"({gap * 1000.0:.1f} mm).")
                return
        self._links_match_at = time.monotonic()

    def _fail_and_pause(self, reason):
        self.failure_reason = reason
        self.get_logger().error(reason)

    def pause_physics_and_wait(self):
        if not self.pause_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error("Gazebo pause service is unavailable after failure.")
            return
        future = self.pause_client.call_async(Empty._request_class())
        ros.spin_until_future_complete(self, future, timeout_sec=2.0)
        if not future.done():
            self.get_logger().error("Timed out while restoring Gazebo paused state.")


def main(args=None):
    ros.init(args=args)
    node = None
    try:
        node = InitialPoseVerifier()
        while ros.ok() and not node.success and not node.failure_reason:
            ros.spin_once(node, timeout_sec=0.1)
        if node.failure_reason:
            node.pause_physics_and_wait()
        return_code = 0 if node.success else 1
    except (KeyboardInterrupt, OSError, KeyError, TypeError, ValueError, ET.ParseError) as exc:
        if node is not None:
            node.get_logger().error(f"Initial pose verification failed: {exc}")
        return_code = 1
    finally:
        if node is not None:
            node.destroy_node()
        ros.try_shutdown()
    raise SystemExit(return_code)


if __name__ == "__main__":
    main()
