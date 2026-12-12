from __future__ import annotations

import unittest
import numpy as np

from hardware.shelf_vision import analyze_shelf_frame, detect_shelf_tiers


class ShelfVisionTests(unittest.TestCase):
    def _make_synthetic_shelf(self) -> np.ndarray:
        # 400x300 gray background
        img = np.full((300, 400, 3), 75, dtype=np.uint8)
        # Red frame: top bar (y=20..32), middle divider (y=135..152), bottom bar (y=265..278)
        red = np.array([235, 65, 55], dtype=np.uint8)
        img[20:32, 30:370] = red
        img[135:152, 30:370] = red
        img[265:278, 30:370] = red
        img[20:278, 30:42] = red
        img[20:278, 358:370] = red

        # Cardboard book on Tier 2 (upright)
        tan = np.array([175, 140, 95], dtype=np.uint8)
        img[55:132, 85:135] = tan

        # Tilted cardboard book on Tier 2 (~22 deg)
        for y in range(60, 130):
            x_shift = int((y - 60) * 0.42)
            img[y, 200 + x_shift : 245 + x_shift] = tan

        # Cardboard book on Tier 1
        img[180:260, 120:195] = tan
        return img

    def test_detect_red_divider_and_books_with_tilt(self) -> None:
        img = self._make_synthetic_shelf()
        tiers = detect_shelf_tiers(img)
        self.assertEqual(tiers["divider_source"], "red_bar")
        self.assertTrue(132 <= tiers["divider_y"] <= 155)
        self.assertTrue(tiers["coverage_complete"])

        res = analyze_shelf_frame(img, include_missing_qr=True)
        self.assertEqual(res["summary"]["tier_2_count"], 2)
        self.assertEqual(res["summary"]["tier_1_count"], 1)
        self.assertGreaterEqual(res["summary"]["tilted_count"], 1)
        self.assertEqual(res["summary"]["missing_qr_count"], 3)

    def test_frame_without_top_boundary_does_not_confirm_both_levels(self) -> None:
        img = self._make_synthetic_shelf()
        img[20:32, 30:370] = 75
        self.assertFalse(detect_shelf_tiers(img)["coverage_complete"])


if __name__ == "__main__":
    unittest.main()
