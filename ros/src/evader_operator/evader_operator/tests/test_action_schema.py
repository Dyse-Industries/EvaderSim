"""Tests for generic ROS Goal schema extraction and option validation."""

from __future__ import annotations

import math
import unittest

from evader_operator.action_schema import apply_options, describe_goal


class _Point:
    def __init__(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0

    @classmethod
    def get_fields_and_field_types(cls) -> dict[str, str]:
        return {"x": "double", "y": "double", "z": "double"}


class _SampleGoal:
    BUILTIN = 0.0
    MODE_FAST = 1

    def __init__(self) -> None:
        self.header = object()
        self.duration_s = 0.0
        self.height_m = 0.0
        self.current_xy = True
        self.trail_m: list[float] = [0.0, 0.0]
        self.target = _Point()

    @classmethod
    def get_fields_and_field_types(cls) -> dict[str, str]:
        return {
            "header": "std_msgs/Header",
            "duration_s": "double",
            "height_m": "double",
            "current_xy": "boolean",
            "trail_m": "sequence<double>",
            "target": "geometry_msgs/Point",
        }


class ActionSchemaTest(unittest.TestCase):
    """Schema extraction skips headers, keeps constants/nested fields, and validates options."""

    def test_describe_goal_extracts_fields_hints_and_constants(self) -> None:
        """Header is skipped; scalar, bool, array, nested group, hints, and constants are kept."""
        schema = describe_goal(
            "sample",
            "Sample",
            "uav",
            _SampleGoal,
            builtin_hints={"height_m": 20.0},
        )
        names = [f["name"] for f in schema["fields"]]
        self.assertEqual(names, ["duration_s", "height_m", "current_xy", "trail_m", "target"])
        self.assertEqual(schema["constants"], {"BUILTIN": 0.0, "MODE_FAST": 1})
        height = next(f for f in schema["fields"] if f["name"] == "height_m")
        self.assertEqual(height["hint"], 20.0)
        target = next(f for f in schema["fields"] if f["name"] == "target")
        self.assertEqual(target["kind"], "group")
        self.assertEqual(
            [f["path"] for f in target["fields"]], ["target.x", "target.y", "target.z"]
        )

    def test_apply_options_sets_values_and_rejects_bad_inputs(self) -> None:
        """Valid options populate nested fields; unknown keys or non-finite numbers raise ValueError."""
        schema = describe_goal("sample", "Sample", "uav", _SampleGoal)
        goal = _SampleGoal()
        apply_options(
            goal,
            {
                "height_m": 15.0,
                "current_xy": False,
                "trail_m": [0.0, 2.0, 5.0, 4.0],
                "target.z": 12.0,
                "duration_s": "",
            },
            schema,
        )
        self.assertEqual(goal.height_m, 15.0)
        self.assertFalse(goal.current_xy)
        self.assertEqual(goal.trail_m, [0.0, 2.0, 5.0, 4.0])
        self.assertEqual(goal.target.z, 12.0)
        self.assertEqual(goal.duration_s, 0.0)

        with self.assertRaises(ValueError):
            apply_options(_SampleGoal(), {"no_such_field": 1.0}, schema)
        with self.assertRaises(ValueError):
            apply_options(_SampleGoal(), {"height_m": math.nan}, schema)
        with self.assertRaises(ValueError):
            apply_options(_SampleGoal(), {"current_xy": "yes"}, schema)


if __name__ == "__main__":
    unittest.main()
