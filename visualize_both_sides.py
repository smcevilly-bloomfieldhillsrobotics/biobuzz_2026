from PIL import Image, ImageDraw
import math
import os
import shutil

W, H = 1400, 1400
MARGIN = 100
FIELD_SIZE = W - 2 * MARGIN  # 1200 px
SCALE = FIELD_SIZE / 144.0

img = Image.new('RGB', (W, H), '#14151e')
draw = ImageDraw.Draw(img)

def f2c(x, y):
    cx = MARGIN + x * SCALE
    cy = (H - MARGIN) - y * SCALE
    return cx, cy

# 6x6 Tile Grid
tile_px = 24.0 * SCALE
for i in range(7):
    x = MARGIN + i * tile_px
    y = (H - MARGIN) - i * tile_px
    draw.line([(x, (H - MARGIN) - FIELD_SIZE), (x, H - MARGIN)], fill='#232635', width=1)
    draw.line([(MARGIN, y), (MARGIN + FIELD_SIZE, y)], fill='#232635', width=1)

# Outer Border
draw.rectangle([MARGIN, (H - MARGIN) - FIELD_SIZE, MARGIN + FIELD_SIZE, H - MARGIN], outline='#555b78', width=2)

# Tile Numbers
for row in range(6):
    for col in range(6):
        num = row * 6 + col + 1
        tx = MARGIN + col * tile_px + 8
        ty = (H - MARGIN) - (row + 1) * tile_px + 8
        draw.text((tx, ty), f"T{num}", fill='#2a2e42')

# Center Hive (X: 60..84, Y: 60..84)
hx1, hy1 = f2c(60.0, 84.0)
hx2, hy2 = f2c(84.0, 60.0)
draw.rectangle([hx1, hy1, hx2, hy2], fill='#2e260a', outline='#ffd600', width=2)
hcx, hcy = f2c(72.0, 72.0)
draw.text((hcx - 38, hcy - 8), "CENTER HIVE", fill='#ffee58')

# AprilTags on South and North Faces
# South Face (Y=60, X=62..82)
st1, st2 = f2c(62.0, 60.0), f2c(82.0, 60.0)
draw.line([st1, st2], fill='#ff5252', width=5)
draw.text((st1[0] - 15, st1[1] + 8), "AprilTags (South Face)", fill='#ff8a80')

# North Face (Y=84, X=62..82)
nt1, nt2 = f2c(62.0, 84.0), f2c(82.0, 84.0)
draw.line([nt1, nt2], fill='#448aff', width=5)
draw.text((nt1[0] - 15, nt1[1] - 18), "AprilTags (North Face)", fill='#82b1ff')

# Target Circle at Center Hive Opening
target_r_in = 7.0
target_r_px = target_r_in * SCALE
draw.ellipse([hcx - target_r_px, hcy - target_r_px, hcx + target_r_px, hcy + target_r_px], outline='#00e676', width=2)

def draw_robot_stance(rx, ry, target_x, target_y, offset_deg, tag_label, is_north_stance=False, is_mirrored_x=False):
    rcx, rcy = f2c(rx, ry)
    robot_size_in = 18.0
    r_half = (robot_size_in / 2.0) * SCALE

    # Vector to Hive center
    dx = target_x - rx
    dy = target_y - ry
    base_heading_rad = math.atan2(dy, dx)
    base_heading_deg = math.degrees(base_heading_rad)

    # Robot heading with offset (+offset turns left relative to heading)
    robot_heading_deg = base_heading_deg + offset_deg
    robot_heading_rad = math.radians(robot_heading_deg)

    cos_h = math.cos(robot_heading_rad)
    sin_h = math.sin(robot_heading_rad)

    # 4 corners
    corners = [
        (-r_half, -r_half),
        (r_half, -r_half),
        (r_half, r_half),
        (-r_half, r_half)
    ]
    rot_corners = []
    for cx_off, cy_off in corners:
        px = rcx + cx_off * cos_h + cy_off * sin_h
        py = rcy - (cx_off * sin_h - cy_off * cos_h)
        rot_corners.append((px, py))

    body_col = '#1e2235' if not is_mirrored_x else '#252033'
    border_col = '#4fc3f7' if not is_mirrored_x else '#ce93d8'
    draw.polygon(rot_corners, fill=body_col, outline=border_col, width=2)

    # Robot front indicator
    fx = rcx + r_half * cos_h
    fy = rcy - r_half * sin_h
    draw.line([(rcx, rcy), (fx, fy)], fill=border_col, width=3)
    draw.ellipse([rcx - 4, rcy - 4, rcx + 4, rcy + 4], fill='#ffffff')

    # Limelight Camera (3.25" Right of center, 4" Back)
    # In robot frame: Forward is +X, Left is +Y, Right is -3.25, Back is -4.0
    cam_r_x = -4.0 * SCALE
    cam_r_y = -3.25 * SCALE
    cam_px = rcx + (cam_r_x * cos_h - cam_r_y * sin_h)
    cam_py = rcy - (cam_r_x * sin_h + cam_r_y * cos_h)
    draw.ellipse([cam_px - 5, cam_py - 5, cam_px + 5, cam_py + 5], fill='#ff9800', outline='#ffffff', width=2)

    # Pollen Launcher (LEFT side: +4 in)
    pollen_r_x = 8.0 * SCALE
    pollen_r_y = 4.0 * SCALE
    pollen_px = rcx + (pollen_r_x * cos_h - pollen_r_y * sin_h)
    pollen_py = rcy - (pollen_r_x * sin_h + pollen_r_y * cos_h)
    draw.ellipse([pollen_px - 4, pollen_py - 4, pollen_px + 4, pollen_py + 4], fill='#ffd600', outline='#ffffff', width=1)

    # Nectar Launcher (RIGHT side: -4 in)
    nectar_r_x = 8.0 * SCALE
    nectar_r_y = -4.0 * SCALE
    nectar_px = rcx + (nectar_r_x * cos_h - nectar_r_y * sin_h)
    nectar_py = rcy - (nectar_r_x * sin_h + nectar_r_y * cos_h)
    draw.ellipse([nectar_px - 5, nectar_py - 5, nectar_px + 5, nectar_py + 5], fill='#00e676', outline='#ffffff', width=2)

    # Target point on tags
    target_tag_y = 60.0 if not is_north_stance else 84.0
    tt_cx, tt_cy = f2c(72.0, target_tag_y)

    # Camera Line of Sight (Orange)
    draw.line([(cam_px, cam_py), (tt_cx, tt_cy)], fill='#ff9800', width=2)

    # Nectar Trajectory Arc (Thick Green)
    draw.line([(nectar_px, nectar_py), (hcx, hcy)], fill='#00e676', width=3)

    # Acceptance cone (+/- 1.0°)
    target_bearing_deg = math.degrees(math.atan2(hcy - nectar_py, hcx - nectar_px))
    cone_dist = 480
    for delta_deg in [-1.0, 1.0]:
        rad_t = math.radians(target_bearing_deg + delta_deg)
        tx_pt = nectar_px + cone_dist * math.cos(rad_t)
        ty_pt = nectar_py + cone_dist * math.sin(rad_t)
        draw.line([(nectar_px, nectar_py), (tx_pt, ty_pt)], fill='#00e676', width=1)

    # Text annotations
    v_dir = 1 if not is_north_stance else -1
    draw.text((rcx - 65, rcy + 25 * v_dir), f"{tag_label}\n({rx:.0f}\", {ry:.0f}\")\nOffset: +{offset_deg:.1f}°", fill='#ffffff')

# 1. South Stance (Tile 4: X=63, Y=14)
draw_robot_stance(63.0, 14.0, 72.0, 72.0, 2.0, "South (Tile 4)", is_north_stance=False, is_mirrored_x=False)

# 2. South Mirrored on X-axis (X = 144 - 63 = 81, Y = 14) -> Tile 3 / Tile 4 seam
draw_robot_stance(81.0, 14.0, 72.0, 72.0, 2.0, "South Mirrored X (Tile 3)", is_north_stance=False, is_mirrored_x=True)

# 3. North Stance (Tile 33: X=55, Y=128)
draw_robot_stance(55.0, 128.0, 72.0, 72.0, 2.0, "North (Tile 33)", is_north_stance=True, is_mirrored_x=False)

# 4. North Mirrored on X-axis (X = 144 - 55 = 89, Y = 128) -> Tile 34
draw_robot_stance(89.0, 128.0, 72.0, 72.0, 2.0, "North Mirrored X (Tile 34)", is_north_stance=True, is_mirrored_x=True)

# Title & Subtitle
draw.text((MARGIN, 25), "FTC BioBuzz - 4-Quadrant Aim Arc & Trajectory Geometry", fill='#ffffff')
draw.text((MARGIN, 45), "Visualizing all 4 field stances with horizontal X-mirroring: South (T4 & T3) and North (T33 & T34)", fill='#888ea8')

# Legend box
ib_x, ib_y = MARGIN + FIELD_SIZE - 360, H - MARGIN - 260
draw.rectangle([ib_x, ib_y, ib_x + 350, ib_y + 245], fill='#1c1f2e', outline='#3f445e', width=2)
draw.text((ib_x + 15, ib_y + 14), "4-QUADRANT GEOMETRY", fill='#ffffff')
draw.line([(ib_x + 15, ib_y + 34), (ib_x + 335, ib_y + 34)], fill='#3f445e', width=1)

draw.ellipse([ib_x + 15, ib_y + 48, ib_x + 25, ib_y + 58], fill='#ffd600', outline='#ffffff', width=1)
draw.text((ib_x + 35, ib_y + 46), "Left Barrel: Pollen Launcher", fill='#fff59d')

draw.ellipse([ib_x + 15, ib_y + 72, ib_x + 25, ib_y + 82], fill='#00e676', outline='#ffffff', width=1)
draw.text((ib_x + 35, ib_y + 70), "Right Barrel: Nectar Launcher", fill='#69f0ae')

draw.line([(ib_x + 15, ib_y + 102), (ib_x + 45, ib_y + 102)], fill='#ff9800', width=2)
draw.text((ib_x + 55, ib_y + 96), "Limelight Sight Line (+tx in view)", fill='#ffb74d')

draw.line([(ib_x + 15, ib_y + 126), (ib_x + 45, ib_y + 126)], fill='#00e676', width=3)
draw.text((ib_x + 55, ib_y + 120), "Nectar Ball Trajectory Arc", fill='#69f0ae')

draw.line([(ib_x + 15, ib_y + 150), (ib_x + 45, ib_y + 150)], fill='#00e676', width=1)
draw.text((ib_x + 55, ib_y + 144), "+/- 1.0° Green Acceptance Cone", fill='#b9f6ca')

draw.text((ib_x + 15, ib_y + 175), "• Aim Offset: +2.0° (Slightly left of center)", fill='#e0e0e0')
draw.text((ib_x + 15, ib_y + 195), "• Both South & North stances mirrored on X", fill='#e0e0e0')
draw.text((ib_x + 15, ib_y + 215), "• RGB turns GREEN inside cone in all stances", fill='#00e676')

out_path = os.path.abspath('doc/both_sides_aim_arc_visualization.png')
if os.path.exists(out_path):
    os.remove(out_path)
img.save(out_path)
shutil.copy(out_path, r'C:\Users\smcev\AppData\Local\Google\AndroidStudio2026.1.4\projects\quickstart.857793a0\.artifacts\f3e6d9b4-1d57-4e13-806e-303034f951a9\both_sides_aim_arc_visualization.png')
print("Successfully generated 4-quadrant X-mirrored visualization at:", out_path)
