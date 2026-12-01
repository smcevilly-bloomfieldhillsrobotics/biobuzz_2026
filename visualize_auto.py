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


def draw_projectile(draw, cx, cy, heading, distance, t):
    import math
    c = math.cos(math.radians(heading))
    s = math.sin(math.radians(heading))
    start_x = cx - (16.875/2.0 * 5) * c
    start_y = cy + (16.875/2.0 * 5) * s
    end_x = start_x + (distance * 5) * c
    end_y = start_y - (distance * 5) * s
    curr_x = start_x + (end_x - start_x) * t
    curr_y = start_y + (end_y - start_y) * t
    draw.ellipse([curr_x - 4, curr_y - 4, curr_x + 4, curr_y + 4], fill="#ffff00", outline="#cc9900", width=2)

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
# Action: Launch directly -> createOrthogonalParkPath -> (18.0, 102.0, 90.0°)
def generate_red_std_routine():
    keyframes = []
    for _ in range(8):
        keyframes.append((63.0, 9.0, 90.0, "START_FLUSH_T3"))
    for i in range(35):
        keyframes.append((63.0, 9.0, 90.0, f"SHOOT_{i}"))
    keyframes.extend(lerp((63.0, 9.0, 90.0), (24.0, 9.0, 90.0), 20, "STRAFE_WEST_TO_X24"))
    keyframes.extend(lerp((24.0, 9.0, 90.0), (36.0, 102.0, 90.0), 32, "DRIVE_NORTH_TO_Y94"))
    keyframes.extend(lerp((36.0, 102.0, 90.0), (18.0, 102.0, 90.0), 14, "SLIDE_WEST_INTO_PARK"))
    for _ in range(15):
        keyframes.append((18.0, 102.0, 90.0, "PARK_HOLD"))
    return keyframes

# 2. Blue Standard:
# Start Pose: blueAprilTagStartPose = (89.0, 135.0, 270.0°)
# Action: Launch directly -> createOrthogonalParkPath -> (126.0, 42.0, 270.0°)
def generate_blue_std_routine():
    keyframes = []
    for _ in range(8):
        keyframes.append((89.0, 135.0, 270.0, "START_FLUSH_T34"))
    for i in range(35):
        keyframes.append((89.0, 135.0, 270.0, f"SHOOT_{i}"))
    keyframes.extend(lerp((89.0, 135.0, 270.0), (120.0, 135.0, 270.0), 20, "STRAFE_EAST_TO_X120"))
    keyframes.extend(lerp((120.0, 135.0, 270.0), (108.0, 42.0, 270.0), 32, "DRIVE_SOUTH_TO_Y50"))
    keyframes.extend(lerp((108.0, 42.0, 270.0), (126.0, 42.0, 270.0), 14, "SLIDE_EAST_INTO_PARK"))
    for _ in range(15):
        keyframes.append((126.0, 42.0, 270.0, "PARK_HOLD"))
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
    keyframes.extend(lerp((55.0, 128.0, 270.0), (36.0, 128.0, 270.0), 12, "PARK_X24"))
    keyframes.extend(lerp((36.0, 128.0, 270.0), (36.0, 114.0, 270.0), 8, "PARK_Y124"))
    keyframes.extend(lerp((36.0, 114.0, 270.0), (18.0, 114.0, 270.0), 10, "PARK_SLIDE"))
    for _ in range(15):
        keyframes.append((18.0, 114.0, 270.0, "PARK_HOLD"))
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
    keyframes.extend(lerp((55.0, 128.0, 270.0), (36.0, 128.0, 270.0), 12, "PARK_X24"))
    keyframes.extend(lerp((36.0, 128.0, 270.0), (36.0, 102.0, 270.0), 10, "PARK_Y94"))
    keyframes.extend(lerp((36.0, 102.0, 270.0), (18.0, 102.0, 270.0), 10, "PARK_SLIDE"))
    for _ in range(15):
        keyframes.append((18.0, 102.0, 270.0, "PARK_HOLD"))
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

    # Step 8: Orthogonal park to Tile 25 top half (18.0, 114.0, 270.0°)
    keyframes.extend(lerp((55.0, 128.0, 270.0), (36.0, 128.0, 270.0), 12, "STRAFE_WEST_TO_X24"))
    keyframes.extend(lerp((36.0, 128.0, 270.0), (36.0, 114.0, 270.0), 8, "ALIGN_PARK_Y124"))
    keyframes.extend(lerp((36.0, 114.0, 270.0), (18.0, 114.0, 270.0), 10, "SLIDE_WEST_INTO_PARK"))
    for _ in range(15):
        keyframes.append((18.0, 114.0, 270.0, "PARK_HOLD"))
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
    # Orthogonal park to Tile 12 bottom half (126.0, 30.0, 90.0°)
    keyframes.extend(lerp((89.0, 16.0, 90.0), (108.0, 16.0, 90.0), 16, "STRAFE_EAST_TO_X120"))
    keyframes.extend(lerp((108.0, 16.0, 90.0), (108.0, 30.0, 90.0), 10, "ALIGN_PARK_Y20"))
    keyframes.extend(lerp((108.0, 30.0, 90.0), (126.0, 30.0, 90.0), 14, "SLIDE_EAST_INTO_PARK"))
    for _ in range(15):
        keyframes.append((126.0, 30.0, 90.0, "PARK_HOLD"))
    return keyframes

# 2D. Blue Simple:
# Start Pose: Centered on Tile 5/6 seam (X=120.0, Y=9.0, 90.0°) against glass
# Action: Drive north along X=120 to Y=20 -> Slide east into Tile 6 / Tile 12 bottom park (126.0, 30.0, 90.0°)
def generate_blue_simple_routine():
    keyframes = []
    for _ in range(8):
        keyframes.append((120.0, 9.0, 90.0, "START_FLUSH_T5_T6"))
    keyframes.extend(lerp((120.0, 9.0, 90.0), (108.0, 30.0, 90.0), 14, "DRIVE_NORTH_TO_Y20"))
    keyframes.extend(lerp((108.0, 30.0, 90.0), (126.0, 30.0, 90.0), 14, "SLIDE_EAST_INTO_PARK"))
    for _ in range(15):
        keyframes.append((126.0, 30.0, 90.0, "PARK_HOLD"))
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
        keyframes.extend(lerp((24.0, 12.0, 90.0), (36.0, 102.0, 90.0), 28, "DRIVE_NORTH_TO_Y94"))
        keyframes.extend(lerp((36.0, 102.0, 90.0), (18.0, 102.0, 90.0), 14, "SLIDE_WEST_INTO_PARK"))
        park_end = (18.0, 102.0, 90.0)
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
        keyframes.extend(lerp((55.0, 125.0, 270.0), (36.0, 102.0, 270.0), 18, "RETURN_TO_X24_Y94"))
        keyframes.extend(lerp((36.0, 102.0, 270.0), (18.0, 102.0, 270.0), 14, "SLIDE_WEST_INTO_PARK"))
        park_end = (18.0, 102.0, 270.0)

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
        keyframes.extend(lerp((120.0, 132.0, 270.0), (108.0, 42.0, 270.0), 32, "DRIVE_SOUTH_TO_Y50"))
        keyframes.extend(lerp((108.0, 42.0, 270.0), (126.0, 42.0, 270.0), 14, "SLIDE_EAST_INTO_PARK"))
        park_end = (126.0, 42.0, 270.0)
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
        keyframes.extend(lerp((89.0, 19.0, 90.0), (108.0, 42.0, 90.0), 16, "RETURN_TO_X120"))
        keyframes.extend(lerp((108.0, 42.0, 90.0), (126.0, 42.0, 90.0), 14, "SLIDE_EAST_INTO_PARK"))
        park_end = (126.0, 42.0, 90.0)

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

            # draw the pink servo panel
            r_c = math.cos(math.radians(rh))
            r_s = math.sin(math.radians(rh))
            armOut = 3.25 * SCALE
            armWidth = 6.0 * SCALE
            L = (ROBOT_L / 2.0) * SCALE
            arm = [
                (r_cx + (L + armOut) * r_c - (armWidth / 2) * r_s, r_cy - (L + armOut) * r_s - (armWidth / 2) * r_c),
                (r_cx + (L + armOut) * r_c + (armWidth / 2) * r_s, r_cy - (L + armOut) * r_s + (armWidth / 2) * r_c),
                (r_cx + L * r_c + (armWidth / 2) * r_s, r_cy - L * r_s + (armWidth / 2) * r_c),
                (r_cx + L * r_c - (armWidth / 2) * r_s, r_cy - L * r_s - (armWidth / 2) * r_c)
            ]
            draw.polygon(arm, fill="#e2367a", outline="#990000")

            for b in range(4):
                phase = ((shoot_idx + b * 7) % 28) / 28.0
                draw_projectile(draw, r_cx, r_cy, rh, 60.0, phase)

        elif "INTAKE" in action:
            r_cx, r_cy = field_to_canvas(rx, ry)
            pulse = int(action.split("_")[-1]) % 10 / 10.0
            r_front_x = r_cx + (ROBOT_L / 2.0 * SCALE) * math.cos(math.radians(rh))
            r_front_y = r_cy - (ROBOT_L / 2.0 * SCALE) * math.sin(math.radians(rh))
            draw.ellipse([r_front_x - 15 - 10*pulse, r_front_y - 15 - 10*pulse, r_front_x + 15 + 10*pulse, r_front_y + 15 + 10*pulse], outline="#00e676", width=3)

        elif "CHECK_CAMERA" in action:
            # Draw a black camera overlay icon/viewfinder to represent camera checking AprilTags
            cam_box_w = 120
            cam_box_h = 70
            cam_x = WIDTH - cam_box_w - 20
            cam_y = 20
            # Black camera body
            draw.rectangle([cam_x, cam_y, cam_x + cam_box_w, cam_y + cam_box_h], fill="#0a0a0c", outline="#4fc3f7", width=2)
            # Camera lens
            lens_cx = cam_x + cam_box_w // 2
            lens_cy = cam_y + cam_box_h // 2 + 4
            draw.ellipse([lens_cx - 20, lens_cy - 20, lens_cx + 20, lens_cy + 20], fill="#1c202a", outline="#00e676", width=2)
            draw.ellipse([lens_cx - 10, lens_cy - 10, lens_cx + 10, lens_cy + 10], fill="#0277bd")
            # Camera top flash bump
            draw.rectangle([cam_x + 15, cam_y - 8, cam_x + 40, cam_y], fill="#0a0a0c", outline="#4fc3f7", width=1)
            # Label
            draw.text((cam_x + 10, cam_y + 4), "CAM CHECK", fill="#00e676")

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



def gen_park_only(color, start_pos):
    kf = []
    if color == "red":
        if start_pos == "std":
            start = (63.0, 9.0, 90.0)
            end = (18.0, 102.0, 90.0)
        elif start_pos == "45":
            start = (39.0, 9.0, 90.0)
            end = (18.0, 102.0, 90.0)
        else:
            start = (63.0, 135.0, 270.0)
            end = (18.0, 114.0, 270.0)
    else:
        if start_pos == "std":
            start = (89.0, 135.0, 270.0)
            end = (126.0, 42.0, 270.0)
        elif start_pos == "45":
            start = (105.0, 135.0, 270.0)
            end = (126.0, 42.0, 270.0)
        else:
            start = (81.0, 9.0, 90.0)
            end = (126.0, 30.0, 90.0)

    for _ in range(8):
        kf.append((start[0], start[1], start[2], "START"))

    mid_x = 36.0 if color == "red" else 120.0
    mid1 = (mid_x, start[1], start[2])
    mid2 = (mid_x, end[1], start[2])

    kf.extend(lerp(start, mid1, 15, "DRIVE_X"))
    kf.extend(lerp(mid1, mid2, 20, "DRIVE_Y"))
    kf.extend(lerp(mid2, end, 15, "SLIDE_PARK"))

    for _ in range(15):
        kf.append((end[0], end[1], end[2], "PARK_HOLD"))

    return kf

def gen_full_auto(color, start_pos, garden_pickup):
    kf = []
    RED_STD, RED_45, RED_OPP = (63.0, 9.0, 90.0), (39.0, 9.0, 90.0), (63.0, 135.0, 270.0)
    RED_SHOOT_STD, RED_SHOOT_OPP = (63.0, 9.0, 90.0), (55.0, 128.0, 270.0)
    RED_CORNER = (10.5, 10.5, 270.0)
    RED_PARK, RED_PARK_OPP = (18.0, 102.0, 90.0), (18.0, 114.0, 270.0)

    BLUE_STD, BLUE_45, BLUE_OPP = (89.0, 135.0, 270.0), (105.0, 135.0, 270.0), (81.0, 9.0, 90.0)
    BLUE_SHOOT_STD, BLUE_SHOOT_OPP = (89.0, 135.0, 270.0), (89.0, 16.0, 90.0)
    BLUE_CORNER = (133.5, 133.5, 90.0)
    BLUE_PARK, BLUE_PARK_OPP = (126.0, 42.0, 270.0), (126.0, 30.0, 90.0)

    if color == "red":
        start = RED_STD if start_pos == "std" else RED_45 if start_pos == "45" else RED_OPP
        shoot1 = RED_SHOOT_STD if start_pos in ["std", "45"] else RED_SHOOT_OPP
        corner = RED_CORNER
        shoot2 = RED_SHOOT_OPP
        park = RED_PARK_OPP if start_pos == "opposite" else RED_PARK
        mid_x = 36.0
    else:
        start = BLUE_STD if start_pos == "std" else BLUE_45 if start_pos == "45" else BLUE_OPP
        shoot1 = BLUE_SHOOT_STD if start_pos in ["std", "45"] else BLUE_SHOOT_OPP
        corner = BLUE_CORNER
        shoot2 = BLUE_SHOOT_OPP
        park = BLUE_PARK_OPP if start_pos == "opposite" else BLUE_PARK
        mid_x = 108.0

    for _ in range(8):
        kf.append((start[0], start[1], start[2], "START"))

    if start_pos == "45":
        if color == "red":
            align = (39.0, 12.0, 65.0)
            kf.extend(lerp(start, align, 10, "ALIGN"))
            kf.extend(lerp(align, shoot1, 15, "TO_SHOOT"))
        else:
            align = (105.0, 132.0, 245.0)
            kf.extend(lerp(start, align, 10, "ALIGN"))
            kf.extend(lerp(align, shoot1, 15, "TO_SHOOT"))
    elif start_pos == "opposite":
        if color == "red":
            kf.extend(lerp(start, (start[0], 128.0, 270.0), 10, "BYPASS"))
            kf.extend(lerp((start[0], 128.0, 270.0), shoot1, 10, "TO_SHOOT"))
        else:
            kf.extend(lerp(start, (start[0], 16.0, 90.0), 10, "BYPASS"))
            kf.extend(lerp((start[0], 16.0, 90.0), shoot1, 10, "TO_SHOOT"))

    for i in range(25):
        kf.append((shoot1[0], shoot1[1], shoot1[2], f"SHOOT_1_{i}"))

    if garden_pickup:
        if color == "red":
            kf.extend(lerp(shoot1, (14.0, shoot1[1], 270.0), 12, "TO_T7"))
            kf.extend(lerp((14.0, shoot1[1], 270.0), (14.0, 36.0, 270.0), 15, "DRIVE_SOUTH"))
            kf.extend(lerp((14.0, 36.0, 270.0), corner, 12, "GLIDE_CORNER"))
            for i in range(16):
                kf.append((corner[0], corner[1], corner[2], f"INTAKE_{i}"))
            kf.extend(lerp(corner, (14.0, 36.0, 270.0), 12, "PULL_OUT"))
            kf.extend(lerp((14.0, 36.0, 270.0), (14.0, shoot2[1], 270.0), 22, "DRIVE_NORTH"))
            kf.extend(lerp((14.0, shoot2[1], 270.0), shoot2, 14, "TO_SHOOT2"))
            for i in range(10):
                kf.append((shoot2[0], shoot2[1], shoot2[2], f"CHECK_CAMERA_{i}"))
        else:
            kf.extend(lerp(shoot1, (130.0, shoot1[1], 90.0), 12, "TO_T12"))
            kf.extend(lerp((130.0, shoot1[1], 90.0), (130.0, 108.0, 90.0), 15, "DRIVE_NORTH"))
            kf.extend(lerp((130.0, 108.0, 90.0), corner, 12, "GLIDE_CORNER"))
            for i in range(16):
                kf.append((corner[0], corner[1], corner[2], f"INTAKE_{i}"))
            kf.extend(lerp(corner, (130.0, 108.0, 90.0), 12, "PULL_OUT"))
            kf.extend(lerp((130.0, 108.0, 90.0), (130.0, shoot2[1], 90.0), 22, "DRIVE_SOUTH"))
            kf.extend(lerp((130.0, shoot2[1], 90.0), shoot2, 14, "TO_SHOOT2"))
            for i in range(10):
                kf.append((shoot2[0], shoot2[1], shoot2[2], f"CHECK_CAMERA_{i}"))

        for i in range(25):
            kf.append((shoot2[0], shoot2[1], shoot2[2], f"SHOOT_2_{i}"))

        kf.extend(lerp(shoot2, (mid_x, shoot2[1], shoot2[2]), 12, "TO_CORRIDOR"))
        kf.extend(lerp((mid_x, shoot2[1], shoot2[2]), (mid_x, park[1], shoot2[2]), 15, "TO_PARK_Y"))
        kf.extend(lerp((mid_x, park[1], shoot2[2]), park, 12, "SLIDE_PARK"))
    else:
        kf.extend(lerp(shoot1, (mid_x, shoot1[1], shoot1[2]), 12, "TO_CORRIDOR"))
        kf.extend(lerp((mid_x, shoot1[1], shoot1[2]), (mid_x, park[1], shoot1[2]), 15, "TO_PARK_Y"))
        kf.extend(lerp((mid_x, park[1], shoot1[2]), park, 12, "SLIDE_PARK"))

    for _ in range(15):
        kf.append((park[0], park[1], park[2], "PARK_HOLD"))

    return kf

if __name__ == '__main__':
    import os
    if not os.path.exists("doc/media"):
        os.makedirs("doc/media")

    for color in ["red", "blue"]:
        r_color = "#d32f2f" if color == "red" else "#1976d2"
        b_color = "#ff7043" if color == "red" else "#42a5f5"
        for start in ["std", "45", "opposite"]:
            render_gif(gen_park_only(color, start), f"doc/media/{color}_{start}_park_only.gif", f"{color.upper()} {start.upper()} Park Only", r_color, b_color)
            render_gif(gen_full_auto(color, start, False), f"doc/media/{color}_{start}_standard.gif", f"{color.upper()} {start.upper()} Standard", r_color, b_color)
            if start != "opposite":
                render_gif(gen_full_auto(color, start, True), f"doc/media/{color}_{start}_garden.gif", f"{color.upper()} {start.upper()} Garden Pickup", r_color, b_color)


    print("Done! Rendered all combinations into doc/media/.")