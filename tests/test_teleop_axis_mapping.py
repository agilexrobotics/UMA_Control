"""ROS-free checks for horizontal pose-increment signs; no robot commands run."""

from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "uma_kinematics/agx_arm_ctrl"))

from agx_arm_ctrl.robot_profile import load_profile
from agx_arm_ctrl.teleop_state import (
    build_heading_mapping,
    build_horizontal_target,
    validate_rotation_axis_sign,
    validate_translation_axis_sign,
)


def rotation(axis, angle):
    cosine, sine = np.cos(angle), np.sin(angle)
    if axis == "x":
        return np.array([[1, 0, 0], [0, cosine, -sine], [0, sine, cosine]])
    if axis == "y":
        return np.array([[cosine, 0, sine], [0, 1, 0], [-sine, 0, cosine]])
    return np.array([[cosine, -sine, 0], [sine, cosine, 0], [0, 0, 1]])


def rotation_vector(vector):
    """Independent Rodrigues-formula oracle for angular-component signing."""
    angle = np.linalg.norm(vector)
    if angle == 0.0:
        return np.eye(3)
    x, y, z = np.asarray(vector) / angle
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * (skew @ skew)


class HorizontalTranslationTests(unittest.TestCase):
    def setUp(self):
        self.arm_start = np.eye(4)
        self.arm_start[:3, 3] = [0.4, -0.3, 0.6]
        self.arm_start[:3, :3] = rotation("x", 0.3) @ rotation("y", -0.2)
        self.handle_start = np.eye(4)
        self.handle_start[:3, 3] = [1.2, -2.3, 3.4]
        self.handle_start[:3, :3] = rotation("z", 0.7) @ rotation("y", 0.4)
        self.handle_current = self.handle_start.copy()
        self.handle_current[:3, 3] += [0.1, 0.2, 0.3]
        self.handle_current[:3, :3] = (
            rotation("y", 0.2) @ rotation("x", -0.1)
            @ self.handle_start[:3, :3]
        )
        self.mapping = build_heading_mapping(self.handle_start[:3, :3])

    def target(self, signs=(1.0, 1.0, 1.0), mapping=None):
        return build_horizontal_target(
            self.arm_start, self.handle_start, self.handle_current,
            self.mapping if mapping is None else mapping,
            translation_axis_sign=signs,
        )

    def test_xy_reversed_z_unchanged(self):
        target = self.target([-1, -1, 1], mapping=np.eye(3))
        np.testing.assert_allclose(
            target[:3, 3] - self.arm_start[:3, 3], [-0.1, -0.2, 0.3],
        )

    def test_z_reversal_keeps_xy_and_rotation_unchanged(self):
        previous = self.target([-1, -1, 1])
        corrected = self.target([-1, -1, -1])
        np.testing.assert_array_equal(corrected[:2, 3], previous[:2, 3])
        np.testing.assert_array_equal(corrected[:3, :3], previous[:3, :3])
        self.assertAlmostEqual(
            corrected[2, 3] - self.arm_start[2, 3],
            -(previous[2, 3] - self.arm_start[2, 3]),
        )

    def test_upright_nero_profile_maps_negative_handle_z_to_positive_base_z(self):
        profile = load_profile(
            str(ROOT / "uma_bringup/config/nero_herizontal.yaml"),
            validate_robot=False,
        )
        handle_current = self.handle_start.copy()
        handle_current[2, 3] -= 0.05
        target = build_horizontal_target(
            self.arm_start, self.handle_start, handle_current, self.mapping,
            translation_axis_sign=profile.handle["translation_axis_sign"],
        )
        np.testing.assert_allclose(
            target[:3, 3] - self.arm_start[:3, 3], [0, 0, 0.05], atol=1e-12,
        )
        np.testing.assert_allclose(
            target[:3, :3], self.arm_start[:3, :3], atol=1e-12,
        )

    def test_zero_displacement_does_not_jump_to_negated_start_position(self):
        for signs in ([-1, -1, 1], [-1, -1, -1]):
            with self.subTest(signs=signs):
                target = build_horizontal_target(
                    self.arm_start, self.handle_start, self.handle_start,
                    self.mapping, signs,
                )
                np.testing.assert_allclose(target, self.arm_start, atol=1e-12)

    def test_rotation_unchanged_for_every_sign_combination(self):
        expected = self.target()[:3, :3]
        for x in (-1, 1):
            for y in (-1, 1):
                for z in (-1, 1):
                    with self.subTest(signs=[x, y, z]):
                        np.testing.assert_array_equal(
                            self.target([x, y, z])[:3, :3], expected,
                        )

    def test_signs_applied_after_heading_mapping_in_base_frame(self):
        mapping = build_heading_mapping(rotation("z", np.pi / 2))
        target = self.target([-1, 1, 1], mapping)
        # Heading maps handle +Y to base +X and handle +X to base -Y.
        # Reverse only base X; signing in handle coordinates would be different.
        np.testing.assert_allclose(
            target[:3, 3] - self.arm_start[:3, 3], [-0.2, -0.1, 0.3],
            atol=1e-12,
        )

    def test_each_translation_axis_can_be_reversed_independently(self):
        delta = self.target()[:3, 3] - self.arm_start[:3, 3]
        for axis in range(3):
            signs = np.ones(3)
            signs[axis] = -1
            with self.subTest(axis=axis):
                np.testing.assert_allclose(
                    self.target(signs)[:3, 3] - self.arm_start[:3, 3],
                    signs * delta,
                )

    def test_default_matches_original_translation_and_rotation(self):
        expected = self.arm_start.copy()
        expected[:3, 3] += self.mapping @ (
            self.handle_current[:3, 3] - self.handle_start[:3, 3]
        )
        rotation_delta = (
            self.handle_current[:3, :3] @ self.handle_start[:3, :3].T
        )
        expected[:3, :3] = (
            self.mapping @ rotation_delta @ self.mapping.T
            @ self.arm_start[:3, :3]
        )
        target = build_horizontal_target(
            self.arm_start, self.handle_start, self.handle_current, self.mapping,
        )
        np.testing.assert_array_equal(target, expected)

    def test_inputs_are_not_mutated(self):
        signs = np.array([-1.0, -1.0, 1.0])
        inputs = [self.arm_start, self.handle_start, self.handle_current,
                  self.mapping, signs]
        copies = [value.copy() for value in inputs]
        target = self.target(signs)
        for actual, expected in zip(inputs, copies):
            np.testing.assert_array_equal(actual, expected)
        self.assertFalse(np.shares_memory(target, self.arm_start))


class HorizontalRotationTests(unittest.TestCase):
    def setUp(self):
        self.arm_start = np.eye(4)
        self.arm_start[:3, :3] = rotation("x", 0.3) @ rotation("y", -0.2)
        self.arm_start[:3, 3] = [0.4, -0.3, 0.6]
        self.handle_start = np.eye(4)
        self.handle_start[:3, :3] = rotation("z", 0.7) @ rotation("y", 0.4)
        self.handle_start[:3, 3] = [1.2, -2.3, 3.4]
        self.mapping = build_heading_mapping(self.handle_start[:3, :3])
        self.profile = load_profile(
            str(ROOT / "uma_bringup/config/nero_herizontal.yaml"),
            validate_robot=False,
        )
        self.signs = validate_rotation_axis_sign(
            self.profile.handle["rotation_axis_sign"]
        )

    def target(self, vector, signs=None):
        current = self.handle_start.copy()
        current[:3, :3] = (
            self.mapping.T @ rotation_vector(vector) @ self.mapping
            @ self.handle_start[:3, :3]
        )
        return build_horizontal_target(
            self.arm_start, self.handle_start, current, self.mapping,
            rotation_axis_sign=self.signs if signs is None else signs,
        )

    def test_nero_pitch_increment_is_reversed_not_absolute_pitch(self):
        for angle in (-0.4, 0.4, -np.pi / 2, np.pi / 2, np.pi):
            with self.subTest(angle=angle):
                target = self.target([0, angle, 0])
                np.testing.assert_allclose(
                    target[:3, :3],
                    rotation("y", -angle) @ self.arm_start[:3, :3], atol=1e-12,
                )
                np.testing.assert_array_equal(target[:3, 3], self.arm_start[:3, 3])

    def test_nero_pure_roll_and_yaw_are_unchanged(self):
        for axis in (0, 2):
            for angle in (-0.4, 0.4):
                vector = np.zeros(3)
                vector[axis] = angle
                with self.subTest(axis=axis, angle=angle):
                    np.testing.assert_allclose(
                        self.target(vector)[:3, :3],
                        self.target(vector, [1, 1, 1])[:3, :3], atol=1e-12,
                    )

    def test_combined_rotations_sign_base_components_and_stay_proper(self):
        vectors = ([0, 0, 0], [0.3, -0.4, 0.2], [1.4, 0.8, -1.2],
                   np.ones(3) * np.pi / np.sqrt(3))
        for x in (-1, 1):
            for y in (-1, 1):
                for z in (-1, 1):
                    signs = np.array([x, y, z])
                    for vector in vectors:
                        with self.subTest(signs=signs, vector=vector):
                            result = self.target(vector, signs)[:3, :3]
                            expected = (
                                rotation_vector(signs * vector)
                                @ self.arm_start[:3, :3]
                            )
                            np.testing.assert_allclose(result, expected, atol=1e-12)
                            np.testing.assert_allclose(result.T @ result, np.eye(3),
                                                       atol=1e-12)
                            self.assertAlmostEqual(np.linalg.det(result), 1.0)

    def test_zero_rotation_keeps_nonzero_start_orientation(self):
        np.testing.assert_allclose(
            self.target([0, 0, 0]), self.arm_start, atol=1e-12,
        )

    def test_rotation_signs_do_not_affect_translation(self):
        current = self.handle_start.copy()
        current[:3, 3] += [0.1, -0.2, 0.3]
        current[:3, :3] = rotation("y", 0.4) @ current[:3, :3]
        targets = [build_horizontal_target(
            self.arm_start, self.handle_start, current, self.mapping,
            translation_axis_sign=self.profile.handle["translation_axis_sign"],
            rotation_axis_sign=signs,
        ) for signs in ([1, 1, 1], self.signs)]
        np.testing.assert_array_equal(targets[0][:3, 3], targets[1][:3, 3])

    def test_inputs_are_not_mutated(self):
        current = self.handle_start.copy()
        current[:3, :3] = rotation("y", 0.4) @ current[:3, :3]
        inputs = [self.arm_start, self.handle_start, current,
                  self.mapping, self.signs]
        copies = [value.copy() for value in inputs]
        build_horizontal_target(
            self.arm_start, self.handle_start, current, self.mapping,
            rotation_axis_sign=self.signs,
        )
        for actual, expected in zip(inputs, copies):
            np.testing.assert_array_equal(actual, expected)


class AxisSignValidationTests(unittest.TestCase):
    def test_valid_signs_return_an_independent_float_vector(self):
        for validator in (validate_translation_axis_sign, validate_rotation_axis_sign):
            for value in ([1, -1, 1], (-1.0, -1.0, 1.0), np.ones(3)):
                with self.subTest(validator=validator.__name__, value=value):
                    result = validator(value)
                    np.testing.assert_array_equal(result, value)
                    self.assertEqual(result.dtype, np.dtype(float))
                    if isinstance(value, np.ndarray):
                        self.assertFalse(np.shares_memory(result, value))

    def test_invalid_values_are_rejected(self):
        values = (
            None, 1, [], [1, 1], [1, 1, 1, 1], [[1, 1, 1]],
            [[1], [1], [1]], [0, 1, 1], [-1, 0.5, 1], [2, 1, 1],
            [1, 1, float("nan")], [float("inf"), 1, 1],
            [1, -float("inf"), 1], ["bad", 1, 1], [1, {}, 1],
        )
        for value in values:
            with self.subTest(value=value):
                with self.assertRaisesRegex(ValueError, "translation_axis_sign"):
                    validate_translation_axis_sign(value)
                with self.assertRaisesRegex(ValueError, "translation_axis_sign"):
                    build_horizontal_target(
                        np.eye(4), np.eye(4), np.eye(4), np.eye(3), value,
                    )
                with self.assertRaisesRegex(ValueError, "rotation_axis_sign"):
                    validate_rotation_axis_sign(value)
                with self.assertRaisesRegex(ValueError, "rotation_axis_sign"):
                    build_horizontal_target(
                        np.eye(4), np.eye(4), np.eye(4), np.eye(3),
                        rotation_axis_sign=value,
                    )

    def test_only_upright_nero_profile_reverses_xyz(self):
        config_dir = ROOT / "uma_bringup/config"
        for path in sorted(config_dir.glob("*.yaml")):
            with self.subTest(profile=path.name):
                profile = load_profile(str(path), validate_robot=False)
                signs = validate_translation_axis_sign(
                    profile.handle.get("translation_axis_sign", [1, 1, 1])
                )
                rotation_signs = validate_rotation_axis_sign(
                    profile.handle.get("rotation_axis_sign", [1, 1, 1])
                )
                if path.name == "nero_herizontal.yaml":
                    self.assertEqual(profile.installation_pos, "horizontal")
                    np.testing.assert_array_equal(signs, [-1, -1, -1])
                    np.testing.assert_array_equal(rotation_signs, [1, -1, 1])
                else:
                    self.assertNotIn("translation_axis_sign", profile.handle)
                    self.assertNotIn("rotation_axis_sign", profile.handle)
                    np.testing.assert_array_equal(signs, [1, 1, 1])
                    np.testing.assert_array_equal(rotation_signs, [1, 1, 1])


if __name__ == "__main__":
    unittest.main()
