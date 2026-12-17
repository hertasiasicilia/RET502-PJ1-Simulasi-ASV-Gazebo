"""Regression tests for stopping at the home target."""
import os
import sys
import unittest
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from obstacle_sim.avoider_core import Avoider  # noqa: E402


class HomeFinishTest(unittest.TestCase):
    def test_lateral_error_does_not_trigger_done(self):
        avoider = Avoider()
        avoider.phase = "RETURN"
        avoider.stage = "HOME"
        tag = SimpleNamespace(color="blue", x=0.30, y=0.08, near_x=0.0)
        avoider._gated_tags = lambda *_args: [tag]

        v, w, state = avoider._return_step([], (0.01, -0.08, 1.0), 1.0)

        self.assertEqual(state, "HOME_FINAL")
        self.assertFalse(avoider.done)
        # Saat bearing besar, pendekatan akhir harus menyelaraskan arah
        # terlebih dahulu agar tidak membuat lintasan melengkung keluar arena.
        self.assertEqual(v, 0.0)
        self.assertNotEqual(w, 0.0)

    def test_done_requires_visual_confirmation_at_home(self):
        avoider = Avoider()
        avoider.phase = "RETURN"
        avoider.stage = "HOME"
        tag = SimpleNamespace(color="blue", x=0.09, y=0.0, near_x=0.0)
        avoider._gated_tags = lambda *_args: [tag]

        v, w, state = avoider._return_step([], (0.01, 0.01, 0.0), 1.0)

        self.assertEqual(state, "DONE")
        self.assertTrue(avoider.done)
        self.assertEqual((v, w), (0.0, 0.0))

    def test_finish_moves_to_map_center_after_visual_confirmation(self):
        avoider = Avoider()
        avoider.phase = "RETURN"
        avoider.stage = "HOME"
        tag = SimpleNamespace(color="blue", x=0.09, y=0.0, near_x=0.0)
        avoider._gated_tags = lambda *_args: [tag]

        v, w, state = avoider._return_step([tag], (0.11, 0.0, 0.0), 1.0)

        self.assertEqual(state, "HOME_FINAL")
        self.assertFalse(avoider.done)
        self.assertEqual(v, 0.0)
        self.assertNotEqual(w, 0.0)

    def test_odometry_at_home_without_visible_tag_searches_instead_of_finishing(self):
        avoider = Avoider()
        avoider.phase = "RETURN"
        avoider.stage = "HOME"

        v, w, state = avoider._return_step([], (0.0, 0.0, 0.0), 1.0)

        self.assertEqual(state, "HOME_SEARCH")
        self.assertFalse(avoider.done)
        self.assertEqual(v, 0.0)
        self.assertNotEqual(w, 0.0)

    def test_line_correction_cannot_trigger_home_completion(self):
        avoider = Avoider(hints={"home_path": [(0.0, 0.0), (1.0, 0.0)]})
        avoider.phase = "RETURN"
        avoider.stage = "HOME"
        avoider.path_idx = 1
        avoider.path_off = np.array([0.08, 0.10])

        v, w, state = avoider._return_step([], (0.08, 0.10, 0.0), 1.0)

        self.assertEqual(state, "HOME_ODOM")
        self.assertFalse(avoider.done)
        self.assertEqual(v, 0.0)
        self.assertNotEqual(w, 0.0)

    def test_visual_confirmation_latches_while_robot_moves_to_map_center(self):
        avoider = Avoider()
        avoider.phase = "RETURN"
        avoider.stage = "HOME"
        tag = SimpleNamespace(color="blue", x=0.30, y=0.15, near_x=0.10)
        avoider._gated_tags = lambda *_args: [tag]

        v, w, state = avoider._return_step([tag], (0.10, 0.0, 0.0), 1.0)

        self.assertEqual(state, "HOME_FINAL")
        self.assertFalse(avoider.done)
        self.assertEqual(v, 0.0)
        self.assertNotEqual(w, 0.0)


if __name__ == "__main__":
    unittest.main()
