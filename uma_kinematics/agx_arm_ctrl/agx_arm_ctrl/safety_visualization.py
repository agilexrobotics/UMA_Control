"""Read-only RViz safety boundaries and live protected-point visualization.

Uses the same profile, runtime frames and inequalities as teleop IK. This is
operator feedback, not a motion interlock or whole-mesh collision detector.
"""

from itertools import product
import math
import time

import numpy as np
import pinocchio as pin
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

from .robot_profile import load_profile

BLUE = (0.15, 0.65, 1.0, 0.7)
ORANGE = (1.0, 0.55, 0.1, 0.25)
YELLOW = (1.0, 0.85, 0.1, 0.9)
GREEN = (0.15, 1.0, 0.25, 1.0)
RED = (1.0, 0.15, 0.15, 1.0)
GRAY = (0.65, 0.65, 0.65, 1.0)


def box_edges(low, high):
    """Return the twelve box edges as LINE_LIST points."""
    corners = np.array(list(product(*zip(low, high))), dtype=float)
    return [corners[index] for i in range(8) for j in range(i + 1, 8)
            if (i ^ j) in (1, 2, 4) for index in (i, j)]


def plane_triangles(point, normal, size):
    """Draw a finite square patch of an infinite plane."""
    normal = np.asarray(normal, dtype=float)
    normal /= np.linalg.norm(normal)
    axis = np.eye(3)[np.argmin(np.abs(normal))]
    u = np.cross(normal, axis)
    u *= size / (2.0 * np.linalg.norm(u))
    v = np.cross(normal, u)
    p = np.asarray(point, dtype=float)
    corners = [p - u - v, p + u - v, p + u + v, p - u + v]
    return [corners[i] for i in (0, 1, 2, 0, 2, 3)]


def wall_clearance(wall, point):
    """Non-negative iff a protected point meets the IK plane inequality."""
    sign = 1.0 if wall.keep_side == "positive" else -1.0
    return sign * np.dot(wall.normal, np.asarray(point) - wall.point) - wall.margin


def box_clearance(box, point):
    """Minimum clearance to the six margin-inset IK workspace boundaries."""
    point = np.asarray(point)
    return float(min(np.min(point - (np.asarray(box.min) + box.margin)),
                     np.min((np.asarray(box.max) - box.margin) - point)))


class SafetyScene:
    """Build boundaries and protected points in profile.base_frame using FK."""

    def __init__(self, profile, side, wall_size=1.0):
        self.profile = profile
        self.box = profile.workspace_for(side)
        self.walls = profile.virtual_walls
        self.wall_size = wall_size
        if not math.isfinite(wall_size) or wall_size <= 0.0:
            raise ValueError("wall_size must be finite and positive")
        if self.box and np.any(np.asarray(self.box.min) + self.box.margin >=
                               np.asarray(self.box.max) - self.box.margin):
            raise ValueError("workspace margin leaves an empty box")
        self.model = pin.buildModelFromUrdf(profile.urdf_path_abs)
        if profile.locked_joints:
            self.model = pin.buildReducedModel(
                self.model, profile.locked_joints,
                reference_configuration=np.zeros(self.model.nq),
            )
        # Keep runtime frame placements identical to Arm_IK, including the
        # joint-origin shorthand (attached to the joint's parent, not its tip).
        if profile.ee_frame is None:
            off = profile.ee_offset
            self._add_frame("ee", off.parent_joint, off.xyz, off.rpy)
        for name, frame in profile.safety_frames.items():
            if frame.auto:
                jid = self.model.getJointId(frame.parent_joint)
                self.model.addFrame(pin.Frame(
                    name, self.model.parents[jid], self.model.jointPlacements[jid],
                    pin.FrameType.OP_FRAME,
                ))
            else:
                self._add_frame(name, frame.parent_joint, frame.xyz, frame.rpy)
        self.data = self.model.createData()
        self.protected = sorted({name for wall in self.walls for name in wall.protected_frames}
                                | set(self.box.protected_frames if self.box else []))

    def _add_frame(self, name, parent, xyz, rpy):
        self.model.addFrame(pin.Frame(
            name, self.model.getJointId(parent),
            pin.SE3(pin.rpy.rpyToMatrix(*rpy), np.asarray(xyz, dtype=float)),
            pin.FrameType.OP_FRAME,
        ))

    def update(self, q):
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        base = self.data.oMf[self.model.getFrameId(self.profile.base_frame)]
        return {frame.name: base.inverse() * self.data.oMf[i]
                for i, frame in enumerate(self.model.frames)}

    def clearances(self, poses, name):
        result = []
        for wall in self.walls:
            if name in wall.protected_frames:
                local = poses[wall.frame].inverse() * poses[name]
                result.append(wall_clearance(wall, local.translation))
        if self.box and name in self.box.protected_frames:
            local = poses[self.box.frame].inverse() * poses[name]
            result.append(box_clearance(self.box, local.translation))
        return result

    def markers(self, q, stamp, fresh=False):
        poses = self.update(pin.neutral(self.model) if q is None else q)
        markers = []

        def add(namespace, kind, points=(), color=BLUE, width=0.004, text=""):
            marker = Marker()
            marker.header.frame_id = self.profile.base_frame
            marker.header.stamp = stamp
            marker.ns = namespace
            marker.id = len(markers)
            marker.type = kind
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = width
            if kind == Marker.TRIANGLE_LIST:
                marker.scale.x = marker.scale.y = marker.scale.z = 1.0
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
            marker.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in points]
            marker.text = text
            marker.lifetime = Duration(sec=1)
            markers.append(marker)
            return marker

        def label(namespace, position, text, color=YELLOW):
            marker = add(namespace, Marker.TEXT_VIEW_FACING, color=color, width=0.035, text=text)
            marker.pose.position = Point(x=float(position[0]), y=float(position[1]),
                                         z=float(position[2]))

        def has_pose(frame):
            # Do not guess a moving reference frame at neutral before feedback.
            return q is not None or self.model.frames[self.model.getFrameId(frame)].parentJoint == 0

        if self.box and has_pose(self.box.frame):
            box = self.box
            transform = poses[box.frame]
            add("workspace_outer", Marker.LINE_LIST,
                [transform * p for p in box_edges(box.min, box.max)])
            low = np.asarray(box.min) + box.margin
            high = np.asarray(box.max) - box.margin
            add("workspace_limit", Marker.LINE_LIST,
                [transform * p for p in box_edges(low, high)], YELLOW)
            volume = add("workspace_volume", Marker.CUBE,
                         color=(0.15, 0.65, 1.0, 0.045))
            center = transform * ((low + high) / 2.0)
            volume.pose.position = Point(x=float(center[0]), y=float(center[1]),
                                         z=float(center[2]))
            quaternion = pin.Quaternion(transform.rotation)
            volume.pose.orientation.x = float(quaternion.x)
            volume.pose.orientation.y = float(quaternion.y)
            volume.pose.orientation.z = float(quaternion.z)
            volume.pose.orientation.w = float(quaternion.w)
            volume.scale.x, volume.scale.y, volume.scale.z = (high - low).tolist()
            label("workspace_label", transform * (np.asarray(box.max) + [0, 0, 0.05]),
                  f"workspace | margin={box.margin:.3f}m | points={','.join(box.protected_frames)}")

        for wall in self.walls:
            if not has_pose(wall.frame):
                continue
            transform = poses[wall.frame]
            point = np.asarray(wall.point)
            normal = np.asarray(wall.normal)
            sign = 1.0 if wall.keep_side == "positive" else -1.0
            limit = point + sign * normal * wall.margin
            add("wall_surface", Marker.TRIANGLE_LIST,
                [transform * p for p in plane_triangles(point, normal, self.wall_size)], ORANGE)
            patch = plane_triangles(limit, normal, self.wall_size)
            add("wall_limit", Marker.LINE_LIST,
                [transform * patch[i] for i in (0, 1, 1, 2, 2, 5, 5, 0)], YELLOW)
            arrow = add("wall_allowed_side", Marker.ARROW,
                        [transform * point, transform * (point + sign * normal * 0.18)], GREEN)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.012, 0.025, 0.035
            label("wall_label", transform * (limit + sign * normal * 0.06),
                  f"{wall.name} | {wall.keep_side} | margin={wall.margin:.3f}m")

        outside = []
        if q is not None:
            for name in self.protected:
                violated = any(value < 0.0 for value in self.clearances(poses, name))
                if violated:
                    outside.append(name)
                color = (RED if violated else GREEN) if fresh else GRAY
                status = ("OUTSIDE" if violated else "inside") if fresh else "STALE"
                marker = add("protected_points", Marker.SPHERE, color=color, width=0.025)
                p = poses[name].translation
                marker.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
                label("protected_labels", p + [0, 0, 0.045], f"{name}: {status}", color)
        status = "WAITING FOR LIVE FEEDBACK" if q is None else "STALE FEEDBACK"
        if fresh:
            status = "OUTSIDE: " + ",".join(outside) if outside else "protected points inside"
        if not self.protected:
            status = "no safety constraints configured"
        label("safety_status", [0, 0, 0.85], f"{status}\nvisualization only; not whole-mesh collision",
              GRAY if not fresh else (RED if outside else GREEN))
        return MarkerArray(markers=markers)


class SafetyVisualizationNode(Node):
    """Publish read-only markers; never publish robot commands or edit profiles."""

    def __init__(self):
        super().__init__("safety_visualization")
        self.declare_parameter("profile_path", "")
        self.declare_parameter("side", "right")
        self.declare_parameter("feedback_topic", "/feedback/joint_states_right")
        self.declare_parameter("wall_size", 1.0)
        self.declare_parameter("feedback_timeout_sec", 1.0)
        side = self.get_parameter("side").value
        if side not in ("left", "right"):
            raise ValueError("side must be left/right")
        self.timeout = float(self.get_parameter("feedback_timeout_sec").value)
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("feedback_timeout_sec must be finite and positive")
        profile = load_profile(self.get_parameter("profile_path").value)
        self.scene = SafetyScene(profile, side, float(self.get_parameter("wall_size").value))
        self.q = None
        self.received_at = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(MarkerArray, "/arm_safety/markers", qos)
        self.create_subscription(JointState, self.get_parameter("feedback_topic").value,
                                 self.feedback_callback, 1)
        self.create_timer(0.1, self.publish_markers)
        self.get_logger().info(
            f"Read-only safety display: {len(self.scene.walls)} walls, "
            f"workspace={self.scene.box is not None}, protected={self.scene.protected}"
        )

    def feedback_callback(self, msg):
        try:
            q = self.scene.profile.feedback_to_q(msg)
        except ValueError as error:
            self.get_logger().warning(f"Ignoring invalid feedback: {error}", throttle_duration_sec=3.0)
            return
        self.q = q
        self.received_at = time.monotonic()

    def publish_markers(self):
        fresh = self.received_at is not None and time.monotonic() - self.received_at <= self.timeout
        self.publisher.publish(self.scene.markers(self.q, self.get_clock().now().to_msg(), fresh))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SafetyVisualizationNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
