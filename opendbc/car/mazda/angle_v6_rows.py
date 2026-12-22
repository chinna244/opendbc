"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

What the host keeps of each V6 image listed for a car (angle.V6_IMAGES), written by a tool from the images' bytes and D22's file: never
edit a value by hand. tests/v6_image.py compares all of it with an image.

CLAMP_ROWS: the target clamp, 0.1 deg by raw 0.5 km/h, 0 to 300 km/h. The EPS cuts a target beyond it and says so (TGT_CLAMP), and three of
those end DRIVE for a second, so the sender stays inside it (angle.AngleFeedback.target_cap_deg). An image without its row here is
refused as an unknown calibration.
ROM_TABLES: the ROM's slot-path limit table, (speeds raw 0.5 km/h, values u): one pair, because a raised image has speeds of its own.
STOCK_ROW, RAISED_ROW: the cave's ceiling rows, stock's while it raises nothing and the raised one, (speeds, values) too; flat below the
first speed. MON6: the raised limiter rate's own bound on the same speeds.
"""

# D22's row (clamp_row_d22y.json, provisional until D22's R1 has passed it, sha256 68e5d6717406f923)
_D22 = (
  4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700,
  4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700, 4700,
  4700, 4621, 4363, 4126, 3909, 3708, 3522, 3351, 3192, 3044, 2906, 2778, 2658, 2546, 2441, 2343, 2251, 2164, 2082, 2005, 1932, 1863,
  1798, 1737, 1678, 1611, 1548, 1489, 1433, 1380, 1330, 1283, 1238, 1196, 1155, 1117, 1081, 1046, 1014, 982, 952, 924, 897, 871,
  846, 822, 800, 778, 757, 738, 719, 701, 683, 670, 657, 645, 633, 612, 603, 594, 585, 569, 553, 536, 520, 504,
  488, 481, 473, 466, 458, 451, 444, 436, 429, 421, 414, 409, 404, 394, 387, 381, 375, 368, 362, 356, 349, 343,
  337, 330, 324, 318, 311, 305, 299, 293, 287, 281, 275, 269, 265, 261, 257, 253, 249, 245, 241, 237, 232, 230,
  227, 224, 221, 219, 216, 213, 211, 208, 205, 202, 201, 200, 198, 197, 195, 195, 195, 194, 194, 193, 193, 192,
  191, 190, 189, 188, 187, 185, 184, 183, 183, 183, 183, 183, 183, 183, 181, 179, 176, 173, 172, 171, 170, 170,
  170, 169, 168, 166, 164, 163, 161, 159, 157, 155, 154, 152, 150, 149, 148, 146, 145, 144, 143, 142, 140, 139,
  138, 137, 136, 135, 134, 133, 132, 131, 130, 129, 128, 127, 126, 125, 124, 123, 122, 121, 120, 119, 118, 117,
  117, 116, 115, 115, 114, 113, 112, 112, 111, 110, 110, 109, 109, 108, 107, 107, 106, 106, 105, 105, 104, 104,
  103, 103, 102, 102, 102, 101, 101, 100, 100, 100, 99, 99, 98, 98, 98, 97, 97, 97, 96, 96, 96, 95,
  95, 95, 94, 94, 94, 93, 93, 93, 92, 92, 92, 91, 91, 91, 91, 90, 90, 90, 89, 89, 89, 89,
  88, 88, 88, 88, 87, 87, 87, 87, 86, 86, 86, 86, 85, 85, 85, 85, 84, 84, 84, 84, 83, 83,
  83, 83, 83, 82, 82, 82, 82, 82, 81, 81, 81, 81, 81, 80, 80, 80, 80, 80, 79, 79, 79, 79,
  79, 78, 78, 78, 78, 78, 78, 77, 77, 77, 77, 77, 77, 76, 76, 76, 76, 76, 76, 75, 75, 75,
  75, 75, 75, 75, 74, 74, 74, 74, 74, 74, 74, 73, 73, 73, 73, 73, 73, 73, 73, 72, 72, 72,
  72, 72, 72, 72, 71, 71, 71, 71, 71, 70, 70, 70, 70, 70, 70, 69, 69, 69, 69, 69, 69, 69,
  68, 68, 68, 68, 68, 68, 67, 67, 67, 67, 67, 67, 67, 67, 67, 67, 66, 66, 66, 66, 66, 66,
  66, 66, 66, 66, 66, 65, 65, 65, 65, 65, 65, 65, 65, 65, 64, 64, 64, 64, 64, 64, 64, 64,
  64, 63, 63, 63, 63, 63, 63, 63, 63, 63, 62, 62, 62, 62, 62, 62, 62, 62, 62, 62, 61, 61,
  61, 61, 61, 61, 61, 61, 61, 61, 60, 60, 60, 60, 60, 60, 60, 60, 60, 60, 60, 59, 59, 59,
  59, 59, 59, 59, 59, 59, 59, 59, 59, 58, 58, 58, 58, 58, 58, 58, 58, 58, 58, 58, 58, 57,
  57, 57, 57, 57, 57, 57, 57, 57, 57, 57, 57, 57, 57, 56, 56, 56, 56, 56, 56, 56, 56, 56,
  56, 56, 56, 56, 56, 56, 56, 56, 55, 55, 55, 55, 55, 55, 55, 55, 55, 55, 55, 55, 55, 55,
  55, 55, 55, 55, 55, 55, 55, 55, 55, 55, 55, 54, 54, 54, 54, 54, 54, 54, 54, 54, 54, 54,
  54, 54, 54, 54, 54, 54, 54,
)
# PLACEHOLDER with angle.V6_IMAGES: R-S1's name stands for the final image, which carries D22's row
CLAMP_ROWS: dict[str, tuple[int, ...]] = {"R-S1": _D22}
ROM_TABLES: dict[str, tuple[tuple[int, ...], tuple[int, ...]]] = {
  # stock's, in every image that does not raise (sha256 a7cb3861d8477bf1)
  "K": ((20, 40, 60, 80, 100, 120, 160, 200, 240),
        (1724, 1724, 1552, 1379, 862, 862, 862, 862, 862)),
  # the raised image's (sha256 92f8f6850e4ec4a7)
  "R": ((40, 80, 90, 100, 120, 160, 200, 220, 240),
        (1725, 1379, 1236, 1214, 1217, 1036, 914, 862, 862)),
}
# the cave's code constants, from its present candidate: they come once more with the final build
STOCK_ROW: tuple[tuple[int, ...], tuple[int, ...]] = ((40, 80, 90, 120, 160, 240), (1724, 1379, 1120, 346, 345, 345))
STOCK_FLOOR = 862
MON6: tuple[int, ...] = (12818, 9031, 8157, 5535, 5296, 5296)
# D24's set_E3a_y.json E3_yes, to prove (sha256 ca83f8d4abcce4d8)
RAISED_ROW: tuple[tuple[int, ...], tuple[int, ...]] = ((40, 80, 90, 120, 160, 240), (1724, 1379, 1190, 1193, 1016, 776))
