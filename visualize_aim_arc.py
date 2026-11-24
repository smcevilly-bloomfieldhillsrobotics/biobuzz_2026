from PIL import Image, ImageDraw
import math
import os
import shutil

W, H = 1200, 1200
MARGIN = 90
FIELD_SIZE = W - 2 * MARGIN  # 1020 px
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

# Center Hive
hx1, hy1 = f2c(60.0, 84.0)
hx2, hy2 = f2c(84.0, 60.0)
draw.rectangle([hx1, hy1, hx2, hy2], fill='#2e260a', outline='#ffd600', width=2)
hcx, hcy = f2c(72.0, 72.0)
draw.text((hcx - 38, hcy - 8), "CENTER HIVE", fill='#ffee58')

# Audience side Hive face tags (approx y=60, x=64..80)
ht1, ht2 = f2c(62.0, 60.0), f2c(82.0, 60.0)
draw.line([ht1, ht2], fill='#ff5252', width=5)
draw.text((ht1[0] - 15, ht1[1] + 8), "AprilTags (Audience Face)", fill='#ff8a80')

# Target Circle at Center Hive Opening
target_r_in = 7.0
target_r_px = target_r_in * SCALE
draw.ellipse([hcx - target_r_px, hcy - target_r_px, hcx + target_r_px, hcy + target_r_px], outline='#00e676', width=2)
draw.text((hcx + target_r_px + 10, hcy - 6), "Target Basket Opening (Hive Center)", fill='#00e676')

# Robot Stance at typical shooting position (Tile 4: X=63, Y=14)
rx, ry = 63.0, 14.0
rcx, rcy = f2c(rx, ry)
robot_size_in = 18.0
r_half = (robot_size_in / 2.0) * SCALE

# Calculate base line-of-sight angle from robot center to hive center
dx = 72.0 - rx
dy = 72.0 - ry
base_heading_rad = math.atan2(dy, dx)
base_heading_deg = math.degrees(base_heading_rad)

# In Pedro/field coords:
# With Nectar launcher offset (+6.0° offset at 60")
offset_deg = 6.0
robot_heading_deg = base_heading_deg + offset_deg
robot_heading_rad = math.radians(robot_heading_deg)

cos_h = math.cos(robot_heading_rad)
sin_h = math.sin(robot_heading_rad)

# 4 corners of robot rotated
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

draw.polygon(rot_corners, fill='#1e2235', outline='#4fc3f7', width=2)

# Robot front direction indicator
fx = rcx + r_half * cos_h
fy = rcy - r_half * sin_h
draw.line([(rcx, rcy), (fx, fy)], fill='#4fc3f7', width=3)
draw.ellipse([rcx - 4, rcy - 4, rcx + 4, rcy + 4], fill='#ffffff')
draw.text((rcx - 30, rcy + 25), f"Robot Center\n({rx:.0f}\", {ry:.0f}\")", fill='#81d4fa')

# Camera position on robot: 3.5 in right of center, 4 in back of center
cam_r_x = -4.0 * SCALE
cam_r_y = -3.5 * SCALE
cam_px = rcx + (cam_r_x * cos_h - cam_r_y * sin_h)
cam_py = rcy - (cam_r_x * sin_h + cam_r_y * cos_h)
draw.ellipse([cam_px - 5, cam_py - 5, cam_px + 5, cam_py + 5], fill='#ff9800', outline='#ffffff', width=2)
draw.text((cam_px - 145, cam_py + 4), "Limelight Camera\n(3.5\" Right, 4\" Back)", fill='#ffb74d')

# Dual Launchers on front bumper (+8 in forward):
# 1. POLLEN Launcher Barrel (LEFT SIDE: +4 in Left)
pollen_r_x = 8.0 * SCALE
pollen_r_y = 4.0 * SCALE
pollen_px = rcx + (pollen_r_x * cos_h - pollen_r_y * sin_h)
pollen_py = rcy - (pollen_r_x * sin_h + pollen_r_y * cos_h)
draw.ellipse([pollen_px - 5, pollen_py - 5, pollen_px + 5, pollen_py + 5], fill='#ffd600', outline='#ffffff', width=2)
draw.text((pollen_px - 120, pollen_py - 14), "Pollen Launcher (LEFT)", fill='#fff59d')

# 2. NECTAR Launcher Barrel (RIGHT SIDE: -4 in Right)
nectar_r_x = 8.0 * SCALE
nectar_r_y = -4.0 * SCALE
nectar_px = rcx + (nectar_r_x * cos_h - nectar_r_y * sin_h)
nectar_py = rcy - (nectar_r_x * sin_h + nectar_r_y * cos_h)
draw.ellipse([nectar_px - 5, nectar_py - 5, nectar_px + 5, nectar_py + 5], fill='#00e676', outline='#ffffff', width=2)
draw.text((nectar_px + 12, nectar_py - 6), "Nectar Launcher (RIGHT)", fill='#69f0ae')

# Line of sight from Camera to AprilTag Center
draw.line([(cam_px, cam_py), (hcx - 5, hcy + 15)], fill='#ff9800', width=2)

# Trajectory arc / line from Nectar Launcher Barrel directly into Hive Center
draw.line([(nectar_px, nectar_py), (hcx, hcy)], fill='#00e676', width=3)

# Angle from Nectar barrel directly to Hive center in screen coordinates
barrel_to_hive_angle = math.atan2(rcy - hcy, hcx - rcx) # standard cartesian angle
target_bearing_deg = math.degrees(math.atan2(hcy - nectar_py, hcx - nectar_px))

# Tolerance Arc Sector (+/- 1.0° deadband accurately centered on the bold trajectory line)
cone_dist = 560
for delta_deg in [-1.0, 1.0]:
    rad_t = math.radians(target_bearing_deg + delta_deg)
    tx_pt = nectar_px + cone_dist * math.cos(rad_t)
    ty_pt = nectar_py + cone_dist * math.sin(rad_t)
    draw.line([(nectar_px, nectar_py), (tx_pt, ty_pt)], fill='#00e676', width=1)

# Annotations & Title
draw.text((MARGIN, 25), "FTC BioBuzz - Dual Launcher Geometry & Nectar Aim Arc", fill='#ffffff')
draw.text((MARGIN, 45), "Acceptance cone (+/-1.0°) is perfectly centered around the bold trajectory line.", fill='#888ea8')

# Legend / Info box
ib_x, ib_y = MARGIN + FIELD_SIZE - 350, H - MARGIN - 250
draw.rectangle([ib_x, ib_y, ib_x + 340, ib_y + 235], fill='#1c1f2e', outline='#3f445e', width=2)
draw.text((ib_x + 15, ib_y + 14), "DUAL LAUNCHER LAYOUT", fill='#ffffff')
draw.line([(ib_x + 15, ib_y + 34), (ib_x + 325, ib_y + 34)], fill='#3f445e', width=1)

draw.ellipse([ib_x + 15, ib_y + 48, ib_x + 25, ib_y + 58], fill='#ffd600', outline='#ffffff', width=1)
draw.text((ib_x + 35, ib_y + 46), "Left Barrel: Pollen Launcher", fill='#fff59d')

draw.ellipse([ib_x + 15, ib_y + 72, ib_x + 25, ib_y + 82], fill='#00e676', outline='#ffffff', width=1)
draw.text((ib_x + 35, ib_y + 70), "Right Barrel: Nectar Launcher", fill='#69f0ae')

draw.line([(ib_x + 15, ib_y + 102), (ib_x + 45, ib_y + 102)], fill='#ff9800', width=2)
draw.text((ib_x + 55, ib_y + 96), "Camera Sight (+tx in view)", fill='#ffb74d')

draw.line([(ib_x + 15, ib_y + 126), (ib_x + 45, ib_y + 126)], fill='#00e676', width=3)
draw.text((ib_x + 55, ib_y + 120), "Nectar Ball Trajectory Arc", fill='#69f0ae')

draw.line([(ib_x + 15, ib_y + 150), (ib_x + 45, ib_y + 150)], fill='#00e676', width=1)
draw.text((ib_x + 55, ib_y + 144), "+/- 1.0° Green Acceptance Cone", fill='#b9f6ca')

draw.text((ib_x + 15, ib_y + 175), "- AprilTag Distance: 60.0\"", fill='#e0e0e0')
draw.text((ib_x + 15, ib_y + 195), "- Aim Offset: +6.0° (Robot turned left)", fill='#e0e0e0')
draw.text((ib_x + 15, ib_y + 215), "- RGB turns GREEN inside cone", fill='#00e676')

out_path = os.path.abspath('doc/target_aim_arc_visualization.png')
if os.path.exists(out_path):
    os.remove(out_path)
img.save(out_path)
shutil.copy(out_path, r'C:\Users\smcev\AppData\Local\Google\AndroidStudio2026.1.4\projects\quickstart.857793a0\.artifacts\f3e6d9b4-1d57-4e13-806e-303034f951a9\target_aim_arc_visualization.png')
print("Successfully generated dual launcher target aim arc visualization at:", out_path)
