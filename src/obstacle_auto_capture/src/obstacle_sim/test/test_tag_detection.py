import os
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from obstacle_sim.avoider_core import Cam, detect_tags  # noqa: E402


class TagDetectionTest(unittest.TestCase):
    def test_oblique_green_checkpoint_blob_is_detected(self):
        image = np.zeros((240, 320, 3), dtype=np.uint8)
        cv2.rectangle(image, (110, 120), (139, 139), (0, 190, 25), -1)

        tags = detect_tags(image, Cam())

        self.assertEqual([tag.color for tag in tags], ["green"])

    def test_round_green_blob_is_not_a_checkpoint(self):
        image = np.zeros((240, 320, 3), dtype=np.uint8)
        cv2.circle(image, (125, 130), 12, (0, 190, 25), -1)

        self.assertEqual(detect_tags(image, Cam()), [])


if __name__ == "__main__":
    unittest.main()
