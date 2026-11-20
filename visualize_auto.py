import math
import json
import os
from PIL import Image, ImageDraw

WIDTH = 720
HEIGHT = 720
FIELD_SIZE = 144.0  # 144" x 144"
SCALE = WIDTH / FIELD_SIZE  # 5 px per inch

# Actual robot dimensions from PedroConstants.kt
ROBOT_W = 17.75  # Lateral width (across heading)
ROBOT_L = 16.50  # Longitudinal length (along heading)

def field_to_canvas(x, y):
    cx = x * SCALE
    cy = (FIELD_SIZE - y) * SCALE
    return cx, cy

def get_tile_number(col, row):
    return row * 6 + col + 1

def draw_flower_shape(draw, cx_in, cy_in, color="#ff4081", outline="#f50057"):
    cx, cy = field_to_canvas(cx_in, cy_in)
    r = 5.0 * SCALE / 2.0
    for i in range(5):
        angle = math.radians(i * 72)
        px = cx + (r * 0.7) * math.cos(angle)
        py = cy + (r * 0.7) * math.sin(angle)
        pr = r * 0.55
        draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=color, outline=outline, width=1)
    cr = r * 0.4
    draw.ellipse([cx - cr, cy - cr, cx + cr, cy + cr], fill="#ffeb3b", outline="#fbc02d", width=1)

def draw_field(draw):
    for col in range(6):
        for row in range(6):
            x1, y1 = field_to_canvas(col * 24.0, (row + 1) * 24.0)
            x2, y2 = field_to_canvas((col + 1) * 24.0, row * 24.0)
            tile_color = "#2b2e38" if (col + row) % 2 == 0 else "#232630"
            draw.rectangle([x1, y1, x2, y2], fill=tile_color, outline="#3e4354", width=1)
            t_num = get_tile_number(col, row)
            draw.text((x1 + 6, y1 + 6), f"T{t_num}", fill="#545b70")

    draw.rectangle([0, 0, WIDTH - 1, HEIGHT - 1], outline="#60667a", width=3)

    # Center Hive
    hx1, hy1 = field_to_canvas(60.0, 84.0)
    hx2, hy2 = field_to_canvas(84.0, 60.0)
    draw.rectangle([hx1, hy1, hx2, hy2], fill="#47321e", outline="#e69c24", width=3)
    draw.text((hx1 + 25, hy1 + 45), "HIVE", fill="#ffca28")

    # Hive structure markers
    rh_x1, rh_y1 = field_to_canvas(46.0, 91.4)
    rh_x2, rh_y2 = field_to_canvas(48.6, 50.0)
    draw.rectangle([rh_x1, rh_y1, rh_x2, rh_y2], fill="#e53935", outline="#b71c1c", width=1)

    bh_x1, bh_y1 = field_to_canvas(93.9, 91.4)
    bh_x2, bh_y2 = field_to_canvas(96.5, 50.0)
    draw.rectangle([bh_x1, bh_y1, bh_x2, bh_y2], fill="#1e88e5", outline="#0d47a1", width=1)

    # Flowers
    draw_flower_shape(draw, 3.5, 47.0, color="#ff5252", outline="#b71c1c")
    draw_flower_shape(draw, 94.5, 3.5, color="#42a5f5", outline="#0d47a1")
    draw_flower_shape(draw, 140.5, 94.8, color="#42a5f5", outline="#0d47a1")
    draw_flower_shape(draw, 46.8, 140.5, color="#ff5252", outline="#b71c1c")

    fx, fy = field_to_canvas(3.5, 47.0)
    draw.text((fx + 12, fy - 6), "FLOWER", fill="#ff8a80")
    fx, fy = field_to_canvas(94.5, 3.5)
    draw.text((fx - 18, fy - 20), "FLOWER", fill="#90caf9")
    fx, fy = field_to_canvas(140.5, 94.8)
    draw.text((fx - 55, fy - 6), "FLOWER", fill="#90caf9")
    fx, fy = field_to_canvas(46.8, 140.5)
    draw.text((fx - 18, fy + 12), "FLOWER", fill="#ff8a80")

    # Red Park Zone: Full Tile 25 (X: 0..24", Y: 96..120")
    rx1, ry1 = field_to_canvas(0.0, 120.0)
    rx2, ry2 = field_to_canvas(24.0, 96.0)
    draw.rectangle([rx1, ry1, rx2, ry2], fill="#441a1a", outline="#e53935", width=2)
    draw.text((rx1 + 6, ry1 + 8), "RED PARK\n(Tile 25: 24\"x24\")", fill="#ef5350")

    # Blue Park Zone: Full Tile 12 (X: 120..144", Y: 24..48")
    bx1, by1 = field_to_canvas(120.0, 48.0)
    bx2, by2 = field_to_canvas(144.0, 24.0)
    draw.rectangle([bx1, by1, bx2, by2], fill="#142644", outline="#1e88e5", width=2)
    draw.text((bx1 + 6, by1 + 8), "BLUE PARK\n(Tile 12: 24\"x24\")", fill="#42a5f5")

    # 4 Yellow Pollen Balls in Tile 1 (Bottom Left): Touching each other in a line flush against horizontal wall (Y = 1.75")
    ball_dia = 3.5  # 3.5" diameter
    ball_r_in = ball_dia / 2.0  # 1.75"
    ball_r_px = ball_r_in * SCALE

    # Placed in Tile 1 along bottom wall (Y = 1.75"), touching edge-to-edge
    t1_x_start = 2.0 + ball_r_in
    for i in range(4):
        bx = t1_x_start + i * ball_dia  # touching each other: spaced by exact diameter
        by = ball_r_in                  # resting flush against bottom wall
        cx, cy = field_to_canvas(bx, by)
        draw.ellipse([cx - ball_r_px, cy - ball_r_px, cx + ball_r_px, cy + ball_r_px], fill="#ffee58", outline="#f57f17", width=2)
    t1_cx, t1_cy = field_to_canvas(t1_x_start, 5.5)
    draw.text((t1_cx, t1_cy), "Pollen (4)", fill="#ffd54f")

    # 4 Yellow Pollen Balls in Tile 36 (Top Right): Touching each other in a line flush against top wall (Y = 144 - 1.75")
    t36_x_start = 142.0 - (4 * ball_dia) + ball_r_in
    for i in range(4):
        bx = t36_x_start + i * ball_dia # touching each other: spaced by exact diameter
        by = FIELD_SIZE - ball_r_in     # resting flush against top wall
        cx, cy = field_to_canvas(bx, by)
        draw.ellipse([cx - ball_r_px, cy - ball_r_px, cx + ball_r_px, cy + ball_r_px], fill="#ffee58", outline="#f57f17", width=2)
    t36_cx, t36_cy = field_to_canvas(t36_x_start - 2.0, 137.5)
    draw.text((t36_cx, t36_cy), "Pollen (4)", fill="#ffd54f")

    draw.text((10, HEIGHT - 20), "Red Alliance Wall (Bottom / Audience)", fill="#aaaaaa")
    draw.text((10, 8), "Top Scoring Wall (Opposite)", fill="#aaaaaa")

def draw_robot(draw, x, y, heading_deg, color="#e53935"):
    cx, cy = field_to_canvas(x, y)
    hw = (ROBOT_W / 2.0) * SCALE
    hl = (ROBOT_L / 2.0) * SCALE
    rad = math.radians(heading_deg)
    cos_h = math.cos(rad)
    sin_h = math.sin(rad)

    corners = [(+hw, +hl), (+hw, -hl), (-hw, -hl), (-hw, +hl)]
    poly = []
    for lx, ly in corners:
        px = cx + (lx * cos_h - ly * sin_h)
        py = cy - (lx * sin_h + ly * cos_h)
        poly.append((px, py))
    draw.polygon(poly, fill=color, outline="#ffffff")
    front_tip_x = cx + (hl + 10) * cos_h
    front_tip_y = cy - (hl + 10) * sin_h
    draw.line([cx, cy, front_tip_x, front_tip_y], fill="#ffff00", width=3)

def lerp(p1, p2, steps, action_name):
    pts = []
    for i in range(steps):
        t = i / float(steps)
        x = p1[0] + (p2[0] - p1[0]) * t
        y = p1[1] + (p2[1] - p1[1]) * t
        h = p1[2] + (p2[2] - p1[2]) * t
        pts.append((x, y, h, action_name))
    return pts

# =============================================================================
# EXACT IMPLEMENTATIONS FROM ACTUAL PedroPaths.kt AND BaseOpModes
# =============================================================================

# 1. Red Standard:
# Start Pose: (63.0, 9.0, 90.0°)
# Action: Launch directly -> createOrthogonalParkPath -> (12.0, 94.0, 90.0°)
def generate_red_std_routine():
    keyframes = []
    for _ in range(8):
        keyframes.append((63.0, 9.0, 90.0, "START_FLUSH_T3"))
    for i in range(35):
        keyframes.append((63.0, 9.0, 90.0, f"SHOOT_{i}"))
    keyframes.extend(lerp((63.0, 9.0, 90.0), (24.0, 9.0, 90.0), 20, "STRAFE_WEST_TO_X24"))
    keyframes.extend(lerp((24.0, 9.0, 90.0), (24.0, 94.0, 90.0), 32, "DRIVE_NORTH_TO_Y94"))
    keyframes.extend(lerp((24.0, 94.0, 90.0), (12.0, 94.0, 90.0), 14, "SLIDE_WEST_INTO_PARK"))
    for _ in range(15):
        keyframes.append((12.0, 94.0, 90.0, "PARK_HOLD"))
    return keyframes

# 2. Blue Standard:
# Start Pose: blueAprilTagStartPose = (89.0, 135.0, 270.0°)
# Action: Launch directly -> createOrthogonalParkPath -> (132.0, 50.0, 270.0°)
def generate_blue_std_routine():
    keyframes = []
    for _ in range(8):
        keyframes.append((89.0, 135.0, 270.0, "START_FLUSH_T34"))
    for i in range(35):
        keyframes.append((89.0, 135.0, 270.0, f"SHOOT_{i}"))
    keyframes.extend(lerp((89.0, 135.0, 270.0), (120.0, 135.0, 270.0), 20, "STRAFE_EAST_TO_X120"))
    keyframes.extend(lerp((120.0, 135.0, 270.0), (120.0, 50.0, 270.0), 32, "DRIVE_SOUTH_TO_Y50"))
    keyframes.extend(lerp((120.0, 50.0, 270.0), (132.0, 50.0, 270.0), 14, "SLIDE_EAST_INTO_PARK"))
    for _ in range(15):
        keyframes.append((132.0, 50.0, 270.0, "PARK_HOLD"))
    return keyframes

# 2A. Red Opposite Standard (Flipped Y):
# Start Pose: (63.0, 135.0, 270.0°)
def generate_red_opposite_std_routine():
    keyframes = []
    for _ in range(8):
        keyframes.append((63.0, 135.0, 270.0, "START_FLUSH_T33"))
    keyframes.extend(lerp((63.0, 135.0, 270.0), (63.0, 128.0, 270.0), 10, "BYPASS_FLOWER_FORWARD_7IN"))
    keyframes.extend(lerp((63.0, 128.0, 270.0), (55.0, 128.0, 270.0), 10, "STRAFE_TO_LAUNCH_X55"))
    for _ in range(14):
        keyframes.append((55.0, 128.0, 270.0, "WAIT_TAG_CHECK"))
    for i in range(25):
        keyframes.append((55.0, 128.0, 270.0, f"SHOOT_1_{i}"))
    keyframes.extend(lerp((55.0, 128.0, 270.0), (14.0, 128.0, 270.0), 12, "STRAFE_WEST"))
    keyframes.extend(lerp((14.0, 128.0, 270.0), (14.0, 36.0, 270.0), 20, "DRIVE_SOUTH"))
    keyframes.extend(lerp((14.0, 36.0, 270.0), (10.5, 10.5, 270.0), 10, "GLIDE_CORNER"))
    for i in range(16):
        keyframes.append((10.5, 10.5, 270.0, f"INTAKE_CORNER_{i}"))
    keyframes.extend(lerp((10.5, 10.5, 270.0), (14.0, 36.0, 270.0), 10, "PULL_OUT"))
    keyframes.extend(lerp((14.0, 36.0, 270.0), (14.0, 128.0, 270.0), 20, "DRIVE_NORTH"))
    keyframes.extend(lerp((14.0, 128.0, 270.0), (55.0, 128.0, 270.0), 12, "STRAFE_EAST"))
    for i in range(25):
        keyframes.append((55.0, 128.0, 270.0, f"SHOOT_2_{i}"))
    keyframes.extend(lerp((55.0, 128.0, 270.0), (24.0, 128.0, 270.0), 12, "PARK_X24"))
    keyframes.extend(lerp((24.0, 128.0, 270.0), (24.0, 124.0, 270.0), 8, "PARK_Y124"))
    keyframes.extend(lerp((24.0, 124.0, 270.0), (12.0, 124.0, 270.0), 10, "PARK_SLIDE"))
    for _ in range(15):
        keyframes.append((12.0, 124.0, 270.0, "PARK_HOLD"))
    return keyframes

# 2B. Red Intake & Opposite Shoot Auto (Newest Auto):
# Start Pose: aprilTagStartPose = (63.0, 9.0, 90.0°)
# Action: 1st Shoot -> Tile 7 to (10.5, 10.5) Corner Intake -> Return through Tile 7 to (55, 128) -> 2nd Shoot -> Park Tile 25
def generate_red_intake_opposite_routine():
    keyframes = []
    for _ in range(8):
        keyframes.append((63.0, 9.0, 90.0, "START_FLUSH_T3"))
    for i in range(25):
        keyframes.append((63.0, 9.0, 90.0, f"SHOOT_1_{i}"))
    keyframes.extend(lerp((63.0, 9.0, 90.0), (24.0, 9.0, 90.0), 12, "STRAFE_WEST_TO_X24"))
    keyframes.extend(lerp((24.0, 9.0, 90.0), (24.0, 36.0, 90.0), 14, "DRIVE_NORTH_T7"))
    keyframes.extend(lerp((24.0, 36.0, 90.0), (10.5, 10.5, 270.0), 16, "GLIDE_CORNER_270"))
    for i in range(16):
        keyframes.append((10.5, 10.5, 270.0, f"INTAKE_CORNER_{i}"))
    keyframes.extend(lerp((10.5, 10.5, 270.0), (14.0, 36.0, 270.0), 12, "PULL_OUT_T7"))
    keyframes.extend(lerp((14.0, 36.0, 270.0), (14.0, 128.0, 270.0), 22, "DRIVE_NORTH_TO_Y128"))
    keyframes.extend(lerp((14.0, 128.0, 270.0), (55.0, 128.0, 270.0), 14, "STRAFE_EAST_TO_SHOOT"))
    for i in range(25):
        keyframes.append((55.0, 128.0, 270.0, f"SHOOT_2_{i}"))
    keyframes.extend(lerp((55.0, 128.0, 270.0), (24.0, 128.0, 270.0), 12, "PARK_X24"))
    keyframes.extend(lerp((24.0, 128.0, 270.0), (24.0, 94.0, 270.0), 10, "PARK_Y94"))
    keyframes.extend(lerp((24.0, 94.0, 270.0), (12.0, 94.0, 270.0), 10, "PARK_SLIDE"))
    for _ in range(15):
        keyframes.append((12.0, 94.0, 270.0, "PARK_HOLD"))
    return keyframes
    keyframes.extend(lerp((14.0, 128.0, 270.0), (14.0, 36.0, 270.0), 20, "DRIVE_SOUTH_THROUGH_TILE_7"))
    keyframes.extend(lerp((14.0, 36.0, 270.0), (10.5, 10.5, 270.0), 10, "GLIDE_TO_ORIGIN_CORNER_0_0"))

    # Step 5: Intake at (0, 0) corner
    for i in range(16):
        keyframes.append((10.5, 10.5, 270.0, f"INTAKE_AT_CORNER_{i}"))

    # Step 6: Return through Tile 7 back to shoot position (55, 128) @ 270°
    keyframes.extend(lerp((10.5, 10.5, 270.0), (14.0, 36.0, 270.0), 10, "PULL_OUT_THROUGH_TILE_7"))
    keyframes.extend(lerp((14.0, 36.0, 270.0), (14.0, 128.0, 270.0), 20, "DRIVE_NORTH_TO_SHOOT_Y"))
    keyframes.extend(lerp((14.0, 128.0, 270.0), (55.0, 128.0, 270.0), 12, "STRAFE_EAST_TO_SHOOT_X"))

    # Step 7: 2nd Shoot
    for i in range(25):
        keyframes.append((55.0, 128.0, 270.0, f"SHOOT_2_SCALED_RPM_{i}"))

    # Step 8: Orthogonal park to Tile 25 top half (12.0, 124.0, 270.0°)
    keyframes.extend(lerp((55.0, 128.0, 270.0), (24.0, 128.0, 270.0), 12, "STRAFE_WEST_TO_X24"))
    keyframes.extend(lerp((24.0, 128.0, 270.0), (24.0, 124.0, 270.0), 8, "ALIGN_PARK_Y124"))
    keyframes.extend(lerp((24.0, 124.0, 270.0), (12.0, 124.0, 270.0), 10, "SLIDE_WEST_INTO_PARK"))
    for _ in range(15):
        keyframes.append((12.0, 124.0, 270.0, "PARK_HOLD"))
    return keyframes

# 2C. Blue Opposite Standard (Flipped Y):
# Start Pose: blueAprilTagFinalPose = (81.0, 9.0, 90.0°) [Left edge along Tile 3 seam X=72]
# Action: Drive 7" forward (Y=16) -> Strafe to X=89 (blueOppositeShootPose) -> Wait up to 10s -> Shoot -> Park (132, 20)
def generate_blue_opposite_std_routine():
    keyframes = []
    # Start flush at (81, 9, 90°)
    for _ in range(8):
        keyframes.append((81.0, 9.0, 90.0, "START_FLUSH_T4"))
    # Step 1: Drive forward 7" north to Y=16 (avoids bottom flower at X=94.5, Y=3.5!)
    keyframes.extend(lerp((81.0, 9.0, 90.0), (81.0, 16.0, 90.0), 12, "BYPASS_FLOWER_FORWARD_7IN"))
    # Step 2: Strafe East to previous launch X position (89.0, 16.0)
    keyframes.extend(lerp((81.0, 16.0, 90.0), (89.0, 16.0, 90.0), 12, "STRAFE_TO_LAUNCH_X89"))
    # Wait / AprilTag check window
    for _ in range(16):
        keyframes.append((89.0, 16.0, 90.0, "WAIT_TAG_CHECK"))
    # Shoot
    for i in range(35):
        keyframes.append((89.0, 16.0, 90.0, f"SHOOT_{i}"))
    # Orthogonal park to Tile 12 bottom half (132.0, 20.0, 90.0°)
    keyframes.extend(lerp((89.0, 16.0, 90.0), (120.0, 16.0, 90.0), 16, "STRAFE_EAST_TO_X120"))
    keyframes.extend(lerp((120.0, 16.0, 90.0), (120.0, 20.0, 90.0), 10, "ALIGN_PARK_Y20"))
    keyframes.extend(lerp((120.0, 20.0, 90.0), (132.0, 20.0, 90.0), 14, "SLIDE_EAST_INTO_PARK"))
    for _ in range(15):
        keyframes.append((132.0, 20.0, 90.0, "PARK_HOLD"))
    return keyframes

# 2D. Blue Simple:
# Start Pose: Centered on Tile 5/6 seam (X=120.0, Y=9.0, 90.0°) against glass
# Action: Drive north along X=120 to Y=20 -> Slide east into Tile 6 / Tile 12 bottom park (132.0, 20.0, 90.0°)
def generate_blue_simple_routine():
    keyframes = []
    for _ in range(8):
        keyframes.append((120.0, 9.0, 90.0, "START_FLUSH_T5_T6"))
    keyframes.extend(lerp((120.0, 9.0, 90.0), (120.0, 20.0, 90.0), 14, "DRIVE_NORTH_TO_Y20"))
    keyframes.extend(lerp((120.0, 20.0, 90.0), (132.0, 20.0, 90.0), 14, "SLIDE_EAST_INTO_PARK"))
    for _ in range(15):
        keyframes.append((132.0, 20.0, 90.0, "PARK_HOLD"))
    return keyframes

# 3 & 4. Red Alt:
# Start Pose: altStartPose = (39.0, 9.0, 90.0°)
# Initial Align: altIntermediateTarget = (39.0, 12.0, 65.0°)
def generate_red_alt_routine(tag_found=True):
    keyframes = []
    for _ in range(8):
        keyframes.append((39.0, 9.0, 90.0, "START_FLUSH_T2"))
    keyframes.extend(lerp((39.0, 9.0, 90.0), (39.0, 12.0, 65.0), 12, "PULL_OFF_WALL"))

    if tag_found:
        for i in range(35):
            keyframes.append((39.0, 12.0, 65.0, f"SHOOT_{i}"))
        # createOrthogonalParkPath from (39.0, 12.0, 65.0°):
        keyframes.extend(lerp((39.0, 12.0, 65.0), (24.0, 12.0, 90.0), 14, "STRAFE_WEST_TO_LANE"))
        keyframes.extend(lerp((24.0, 12.0, 90.0), (24.0, 94.0, 90.0), 28, "DRIVE_NORTH_TO_Y94"))
        keyframes.extend(lerp((24.0, 94.0, 90.0), (12.0, 94.0, 90.0), 14, "SLIDE_WEST_INTO_PARK"))
        park_end = (12.0, 94.0, 90.0)
    else:
        for _ in range(12):
            keyframes.append((39.0, 12.0, 65.0, "SEARCHING_TAG_LOST"))
        # redAltToOppositePaths():
        # Path 0: (39, 12, 65°) -> (24, 12, 90°)
        keyframes.extend(lerp((39.0, 12.0, 65.0), (24.0, 12.0, 90.0), 14, "BYPASS_WEST_TO_X24"))
        # Path 1: (24, 12, 90°) -> (24, 125, 90°)
        keyframes.extend(lerp((24.0, 12.0, 90.0), (24.0, 125.0, 90.0), 32, "BYPASS_NORTH_TO_Y125"))
        # Path 2: (24, 125, 90°) -> (55, 125, 270°)
        keyframes.extend(lerp((24.0, 125.0, 90.0), (55.0, 125.0, 270.0), 18, "ALIGN_OPPOSITE_LAUNCH"))
        for i in range(35):
            keyframes.append((55.0, 125.0, 270.0, f"SHOOT_OPPOSITE_{i}"))
        # createOrthogonalParkPath from (55, 125, 270°) staying at 270°:
        keyframes.extend(lerp((55.0, 125.0, 270.0), (24.0, 94.0, 270.0), 18, "RETURN_TO_X24_Y94"))
        keyframes.extend(lerp((24.0, 94.0, 270.0), (12.0, 94.0, 270.0), 14, "SLIDE_WEST_INTO_PARK"))
        park_end = (12.0, 94.0, 270.0)

    for _ in range(15):
        keyframes.append((*park_end[:3], "PARK_HOLD"))
    return keyframes

# 5 & 6. Blue Alt: Tile 35 (105, 135, 270°) -> 3" pull South & 25° turn (270° -> 245°) -> Branch A or Branch B
def generate_blue_alt_routine(tag_found=True):
    keyframes = []
    # Actual Code: blueAltStartPose = (105.0, 135.0, 270.0°)
    for _ in range(8):
        keyframes.append((105.0, 135.0, 270.0, "START_FLUSH_T35"))
    # Actual Code: blueAltIntermediateTarget = (105.0, 132.0, 245.0°)
    keyframes.extend(lerp((105.0, 135.0, 270.0), (105.0, 132.0, 245.0), 12, "PULL_OFF_WALL"))

    if tag_found:
        for i in range(35):
            keyframes.append((105.0, 132.0, 245.0, f"SHOOT_{i}"))
        # createOrthogonalParkPath from (105, 132, 245°):
        keyframes.extend(lerp((105.0, 132.0, 245.0), (120.0, 132.0, 270.0), 14, "STRAFE_EAST_TO_LANE"))
        keyframes.extend(lerp((120.0, 132.0, 270.0), (120.0, 50.0, 270.0), 32, "DRIVE_SOUTH_TO_Y50"))
        keyframes.extend(lerp((120.0, 50.0, 270.0), (132.0, 50.0, 270.0), 14, "SLIDE_EAST_INTO_PARK"))
        park_end = (132.0, 50.0, 270.0)
    else:
        for _ in range(12):
            keyframes.append((105.0, 132.0, 245.0, "SEARCHING_TAG_LOST"))
        # blueAltToOppositePaths():
        # Path 0: Strafe to X=120 corridor at Y=132
        keyframes.extend(lerp((105.0, 132.0, 245.0), (120.0, 132.0, 270.0), 14, "BYPASS_EAST_TO_X120"))
        # Path 1: Drive South along X=120 to Y=19
        keyframes.extend(lerp((120.0, 132.0, 270.0), (120.0, 19.0, 270.0), 32, "BYPASS_SOUTH_TO_Y19"))
        # Path 2: Strafe West to (89, 19) rotating to 90°
        keyframes.extend(lerp((120.0, 19.0, 270.0), (89.0, 19.0, 90.0), 18, "ALIGN_OPPOSITE_LAUNCH"))
        for i in range(35):
            keyframes.append((89.0, 19.0, 90.0, f"SHOOT_OPPOSITE_{i}"))
        # createOrthogonalParkPath from (89, 19, 90°):
        keyframes.extend(lerp((89.0, 19.0, 90.0), (120.0, 50.0, 90.0), 16, "RETURN_TO_X120"))
        keyframes.extend(lerp((120.0, 50.0, 90.0), (132.0, 50.0, 90.0), 14, "SLIDE_EAST_INTO_PARK"))
        park_end = (132.0, 50.0, 90.0)

    for _ in range(15):
        keyframes.append((*park_end[:3], "PARK_HOLD"))
    return keyframes

def render_gif(keyframes, output_path, title, robot_color="#d32f2f", breadcrumb_color="#ff7043"):
    frames = []
    hive_center = (72.0, 72.0)
    h_cx, h_cy = field_to_canvas(*hive_center)

    for idx, (rx, ry, rh, action) in enumerate(keyframes):
        im = Image.new("RGB", (WIDTH, HEIGHT), "#1e2029")
        draw = ImageDraw.Draw(im)
        draw_field(draw)

        for prev in keyframes[:idx+1]:
            pcx, pcy = field_to_canvas(prev[0], prev[1])
            draw.point([pcx, pcy], fill=breadcrumb_color)

        draw_robot(draw, rx, ry, rh, color=robot_color)

        if "SHOOT" in action and action.split("_")[-1].isdigit():
            shoot_idx = int(action.split("_")[-1])
            r_cx, r_cy = field_to_canvas(rx, ry)
            for b in range(4):
                phase = ((shoot_idx + b * 7) % 28) / 28.0
                bx = r_cx + (h_cx - r_cx) * phase
                by = r_cy + (h_cy - r_cy) * phase
                r_ball = 7
                draw.ellipse([bx - r_ball, by - r_ball, bx + r_ball, by + r_ball], fill="#ffee58", outline="#f57f17", width=2)
        elif "INTAKE" in action:
            r_cx, r_cy = field_to_canvas(rx, ry)
            draw.ellipse([r_cx - 15, r_cy - 15, r_cx + 15, r_cy + 15], outline="#00e676", width=3)

        draw.text((15, 25), title, fill="#ffffff")
        draw.text((15, HEIGHT - 45), f"Action: {action}", fill="#00e676")
        draw.text((15, HEIGHT - 28), f"Pose: X={rx:.1f}\", Y={ry:.1f}\", Heading={rh:.1f}°", fill="#81d4fa")

        frames.append(im)

    frames[0].save(
        output_path,
        save_all=True,
        append_images=frames[1:],
        duration=75,
        loop=0,
        disposal=2
    )

def main():
    routines = [
        ("red_std_auto.gif", generate_red_std_routine(), "1. Red Standard Auto (Tile 3 Shoot -> Park (12, 94))", "#d32f2f", "#ff7043"),
        ("red_opposite_std_auto.gif", generate_red_opposite_std_routine(), "2. Red Opposite Std Auto (Wait 23s -> 1st Shoot -> Corner Intake -> 2nd Shoot -> Park)", "#d32f2f", "#ff7043"),
        ("red_intake_opposite_shoot_auto.gif", generate_red_intake_opposite_routine(), "10. Red Auto - Shoot -> Corner Intake -> Opposite Shoot -> Park", "#d32f2f", "#ff7043"),
        ("red_alt_auto_tag_found.gif", generate_red_alt_routine(True), "3. Red Alt Auto - Tag Found (Tile 2 Shoot -> Park (12, 94))", "#d32f2f", "#ff7043"),
        ("red_alt_auto_traverse.gif", generate_red_alt_routine(False), "4. Red Alt Auto - Tag Lost (Bypass Corridor -> Shoot -> Park (12, 94))", "#d32f2f", "#ff7043"),
        ("blue_std_auto.gif", generate_blue_std_routine(), "5. Blue Standard Auto (Tile 34 Shoot -> Park (132, 50))", "#1976d2", "#42a5f5"),
        ("blue_opposite_std_auto.gif", generate_blue_opposite_std_routine(), "6. Blue Opposite Std Auto (Tile 4 Wait 23s -> Shoot -> Park)", "#1976d2", "#42a5f5"),
        ("blue_alt_auto_tag_found.gif", generate_blue_alt_routine(True), "7. Blue Alt Auto - Tag Found (Tile 35 Shoot -> Park)", "#1976d2", "#42a5f5"),
        ("blue_alt_auto_traverse.gif", generate_blue_alt_routine(False), "8. Blue Alt Auto - Tag Lost (Tile 35 Bypass -> Bottom Shoot -> Park)", "#1976d2", "#42a5f5"),
        ("blue_simple_auto.gif", generate_blue_simple_routine(), "9. Blue Simple Auto (Tile 5/6 Seam -> Park closer to Tile 6)", "#1976d2", "#42a5f5"),
    ]

    base_dir = "C:/Users/smcev/StudioProjects/Quickstart"
    for filename, kf, title, r_color, b_color in routines:
        path = os.path.join(base_dir, filename)
        render_gif(kf, path, title, robot_color=r_color, breadcrumb_color=b_color)
        print(f"Rendered: {filename}")

if __name__ == "__main__":
    main()
