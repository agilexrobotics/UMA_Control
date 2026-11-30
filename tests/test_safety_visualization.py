"""Offline geometry/marker checks. No ROS nodes, CAN, or robot commands run."""

import unittest
from unittest.mock import patch

import numpy as np
import pinocchio as pin
from builtin_interfaces.msg import Time
from visualization_msgs.msg import Marker

import test_piper_variants as variants
from agx_arm_ctrl.robot_profile import PlaneWall, SafetyFrame, WorkspaceBox, load_profile
from agx_arm_ctrl.safety_visualization import (
    GRAY, GREEN, RED, SafetyScene, box_clearance, box_edges,
    plane_triangles, wall_clearance,
)


class SafetyVisualizationTests(unittest.TestCase):
    def setUp(self):
        self.share = patch("ament_index_python.packages.get_package_share_directory",
                           side_effect=variants.package_share)
        self.share.start()
        self.addCleanup(self.share.stop)

    def profile(self, model="piper_x"):
        return load_profile(str(variants.ROOT / f"uma_bringup/config/{model}_profile.yaml"))

    def test_box_edges_and_inset_clearance(self):
        low, high = [-1, -2, -3], [1, 2, 3]
        edges = box_edges(low, high)
        self.assertEqual(len(edges), 24)
        self.assertEqual(len({tuple(p) for p in edges}), 8)
        for a, b in zip(edges[::2], edges[1::2]):
            self.assertEqual(np.count_nonzero(a != b), 1)
        box = WorkspaceBox("base_link", low, high, 0.1, ["link3"])
        self.assertAlmostEqual(box_clearance(box, [0, 0, 0]), 0.9)
        self.assertAlmostEqual(box_clearance(box, [0.9, 0, 0]), 0.0)
        self.assertLess(box_clearance(box, [0.95, 0, 0]), 0.0)
        self.assertLess(box_clearance(box, [-1.1, 0, 0]), 0.0)

    def test_wall_positive_and_negative_margin_match_ik(self):
        for side, sign in (("positive", 1), ("negative", -1)):
            wall = PlaneWall("test", "base_link", [0.2, 0, 0], [1, 0, 0],
                             side, 0.03, ["ee"])
            self.assertAlmostEqual(wall_clearance(wall, [0.2 + sign * 0.03, 0, 0]), 0.0)
            self.assertLess(wall_clearance(wall, [0.2, 0, 0]), 0.0)
            self.assertGreater(wall_clearance(wall, [0.2 + sign * 0.05, 0, 0]), 0.0)

    def test_plane_patch_is_on_plane_and_has_requested_size(self):
        for normal in ([1, 0, 0], [0, 0, -1], [1, 2, 3]):
            point = np.array([0.3, -0.2, 0.1])
            unit = np.asarray(normal, dtype=float) / np.linalg.norm(normal)
            patch = plane_triangles(point, normal, 0.8)
            self.assertEqual(len(patch), 6)
            np.testing.assert_allclose((np.asarray(patch) - point) @ unit, 0, atol=1e-12)
            self.assertAlmostEqual(np.linalg.norm(patch[1] - patch[0]), 0.8)
            self.assertAlmostEqual(np.linalg.norm(patch[2] - patch[1]), 0.8)

    def test_runtime_frames_match_teleop_fk_for_each_piper_model(self):
        from agx_arm_ctrl.teleop_single_arm_node import Arm_IK
        for model in ("piper", *variants.MODELS):
            with self.subTest(model=model):
                profile = self.profile(model)
                profile.safety_frames["test_point"] = SafetyFrame(
                    "joint4", [0.02, -0.03, 0.01], [0.1, -0.2, 0.3], False,
                )
                scene = SafetyScene(profile, "right")
                solver = Arm_IK(profile)
                q = np.array([0.1, 0.5, -0.5, 0.2, 0.1, -0.2])
                poses = scene.update(q)
                pin.forwardKinematics(solver.model, solver.data, q)
                pin.updateFramePlacements(solver.model, solver.data)
                base = solver.data.oMf[solver.model.getFrameId(profile.base_frame)]
                for name in ("ee", "link3", "wrist_safety_point", "test_point"):
                    expected = base.inverse() * solver.data.oMf[solver.model.getFrameId(name)]
                    np.testing.assert_allclose(poses[name].homogeneous, expected.homogeneous,
                                               atol=1e-12)

    def test_markers_show_effective_margin_in_moving_wall_frame(self):
        profile = self.profile()
        profile.workspace_box = None
        wall = PlaneWall("moving", "joint2", [0.1, 0, 0], [0, 0, 1],
                         "negative", 0.02, ["ee"])
        profile.virtual_walls = [wall]
        scene = SafetyScene(profile, "right")
        q = np.array([0.2, 0.4, -0.3, 0.1, 0.2, -0.1])
        markers = scene.markers(q, Time(), fresh=True).markers
        frame = scene.update(q)[wall.frame]
        for namespace, distance in (("wall_surface", 0.0), ("wall_limit", -wall.margin)):
            marker = next(m for m in markers if m.ns == namespace)
            for p in marker.points:
                local = frame.inverse() * np.array([p.x, p.y, p.z])
                self.assertAlmostEqual(np.dot(wall.normal, local - wall.point), distance)
            self.assertEqual(marker.header.frame_id, profile.base_frame)
        surface = next(m for m in markers if m.ns == "wall_surface")
        self.assertEqual((surface.scale.x, surface.scale.y, surface.scale.z), (1, 1, 1))
        arrow = next(m for m in markers if m.ns == "wall_allowed_side")
        vector = np.array([arrow.points[1].x - arrow.points[0].x,
                           arrow.points[1].y - arrow.points[0].y,
                           arrow.points[1].z - arrow.points[0].z])
        np.testing.assert_allclose(vector, frame.rotation @ (np.asarray(wall.normal) * -0.18))
        waiting = scene.markers(None, Time()).markers
        self.assertFalse(any(m.ns == "wall_surface" for m in waiting))

    def test_live_protected_points_turn_red_and_stale_points_are_gray(self):
        for low, high, expected in (([-10] * 3, [10] * 3, GREEN),
                                    ([10] * 3, [11] * 3, RED)):
            profile = self.profile()
            profile.workspace_box = WorkspaceBox("base_link", low, high, 0.02, ["link3"])
            scene = SafetyScene(profile, "right")
            for fresh, color in ((True, expected), (False, GRAY)):
                markers = scene.markers(np.zeros(6), Time(), fresh=fresh).markers
                point = next(m for m in markers if m.ns == "protected_points")
                self.assertEqual((point.color.r, point.color.g, point.color.b, point.color.a),
                                 tuple(np.float32(v) for v in color))
                self.assertEqual(point.type, Marker.SPHERE)
                self.assertEqual(point.lifetime.sec, 1)
                if not fresh:
                    self.assertIn("STALE", next(m.text for m in markers if m.ns == "protected_labels"))
            waiting = scene.markers(None, Time()).markers
            self.assertFalse(any(m.ns == "protected_points" for m in waiting))
            self.assertIn("WAITING", next(m.text for m in waiting if m.ns == "safety_status"))

    def test_sided_workspace_and_degenerate_margin(self):
        profile = self.profile()
        left = profile.workspace_box
        right = WorkspaceBox("base_link", [-1] * 3, [1] * 3, 0.1, ["ee"])
        profile.workspace_box = {"left": left, "right": right}
        self.assertIs(SafetyScene(profile, "left").box, left)
        self.assertIs(SafetyScene(profile, "right").box, right)
        right.margin = 1.0
        with self.assertRaisesRegex(ValueError, "empty box"):
            SafetyScene(profile, "right")

    def test_workspace_volume_is_the_margin_inset_box(self):
        scene = SafetyScene(self.profile(), "right")
        markers = scene.markers(np.zeros(6), Time(), fresh=True).markers
        volume = next(m for m in markers if m.ns == "workspace_volume")
        np.testing.assert_allclose([volume.scale.x, volume.scale.y, volume.scale.z],
                                   np.asarray(scene.box.max) - scene.box.min - 2 * scene.box.margin)
        np.testing.assert_allclose([volume.pose.position.x, volume.pose.position.y,
                                    volume.pose.position.z],
                                   (np.asarray(scene.box.min) + scene.box.max) / 2)


if __name__ == "__main__":
    unittest.main()
