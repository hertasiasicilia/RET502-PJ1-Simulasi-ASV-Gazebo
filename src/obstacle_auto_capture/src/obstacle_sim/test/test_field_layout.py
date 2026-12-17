import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from obstacle_sim import field_layout as fl  # noqa: E402


class FieldLayoutTest(unittest.TestCase):
    def test_world_contains_only_requested_three_meter_arena(self):
        for side in ("left", "right"):
            with self.subTest(side=side):
                sdf = fl.build_world_sdf(side)
                other = "right" if side == "left" else "left"
                self.assertIn(f"<model name='ball_{side}_", sdf)
                self.assertNotIn(f"<model name='ball_{other}_", sdf)
                self.assertIn("<size>3.0 3.0 0.01</size>", sdf)
                self.assertEqual(sdf.count("<model name='ball_"), 20)
                self.assertIn(f"start_biru_{side}", sdf)
                self.assertNotIn(f"start_biru_{other}", sdf)

    def test_right_start_is_mirrored_inside_single_arena(self):
        left = fl.start_pose("left")
        right = fl.start_pose("right")

        self.assertAlmostEqual(left[0] + right[0], fl.FIELD_W)
        self.assertAlmostEqual(left[1], right[1])
        self.assertGreaterEqual(right[0], 0.0)
        self.assertLessEqual(right[0], fl.FIELD_W)

    def test_world_start_pose_maps_to_local_odom_origin_for_each_side(self):
        for side in ("left", "right"):
            with self.subTest(side=side):
                self.assertEqual(fl.world_to_odom_pose(fl.start_pose(side), side), (0.0, 0.0, 0.0))

    def test_rejects_unknown_side(self):
        with self.assertRaises(ValueError):
            fl.build_world_sdf("middle")


if __name__ == "__main__":
    unittest.main()
