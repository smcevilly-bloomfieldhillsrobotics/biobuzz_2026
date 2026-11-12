import math
from PIL import Image, ImageDraw

# Visualization of Tiles 19, 20, 25, 26 (Red Park Cluster):
# Coordinate span in FTC field inches:
# X: 0.0 to 48.0 (48" span: Tile 19/25 = 0..24", Tile 20/26 = 24..48")
# Y: 72.0 to 120.0 (48" span: Tile 19/20 = 72..96", Tile 25/26 = 96..120")
#
# Red Park Pose (Point-reflected / Mirrored from Blue (132, 50, 270°)):
# X_red = 144 - 132 = 12.0" (Center of Tile 25 X-axis: 0 to 24")
# Y_red = 144 - 50 = 94.0" (Center across Tile 19 / Tile 25 seam: 94 - 8.25 = 85.75", 94 + 8.25 = 102.25")
# Heading_red = 90.0° (Facing North)

FIELD_SIZE_PX = 1440
SCALE = FIELD_SIZE_PX / 48.0  # 30 px per inch

MARGIN_LEFT = 110
MARGIN_RIGHT = 60
MARGIN_TOP = 80
MARGIN_BOTTOM = 90

CANVAS_W = MARGIN_LEFT + FIELD_SIZE_PX + MARGIN_RIGHT
CANVAS_H = MARGIN_TOP + FIELD_SIZE_PX + MARGIN_BOTTOM

def to_px(x_in, y_in):
    px = MARGIN_LEFT + (x_in - 0.0) * SCALE
    py = MARGIN_TOP + (120.0 - y_in) * SCALE
    return px, py

im = Image.new("RGB", (CANVAS_W, CANVAS_H), "#0b0d13")
draw = ImageDraw.Draw(im)

# =============================================================================
# 1. 4 Field Tiles (2x2 Grid)
# =============================================================================
# Tile 25: (0..24, 96..120) - Top-Left
x1, y1 = to_px(0.0, 120.0)
x2, y2 = to_px(24.0, 96.0)
draw.rectangle([x1, y1, x2, y2], fill="#161922", outline="#2e3547", width=2)
draw.text((x1 + 25, y1 + 25), "TILE 25\n(X: 0\" to 24\", Y: 96\" to 120\")", fill="#475569")

# Tile 26: (24..48, 96..120) - Top-Right
x1, y1 = to_px(24.0, 120.0)
x2, y2 = to_px(48.0, 96.0)
draw.rectangle([x1, y1, x2, y2], fill="#1b1f2b", outline="#2e3547", width=2)
draw.text((x1 + 25, y1 + 25), "TILE 26\n(X: 24\" to 48\", Y: 96\" to 120\")", fill="#475569")

# Tile 19: (0..24, 72..96) - Bottom-Left
x1, y1 = to_px(0.0, 96.0)
x2, y2 = to_px(24.0, 72.0)
draw.rectangle([x1, y1, x2, y2], fill="#1b1f2b", outline="#2e3547", width=2)
draw.text((x1 + 25, y1 + 25), "TILE 19\n(X: 0\" to 24\", Y: 72\" to 96\")", fill="#475569")

# Tile 20: (24..48, 72..96) - Bottom-Right
x1, y1 = to_px(24.0, 96.0)
x2, y2 = to_px(48.0, 72.0)
draw.rectangle([x1, y1, x2, y2], fill="#161922", outline="#2e3547", width=2)
draw.text((x1 + 25, y1 + 25), "TILE 20\n(X: 24\" to 48\", Y: 72\" to 96\")", fill="#475569")

# =============================================================================
# 2. Every Single Inch Tick + Number (X: 0..48, Y: 72..120)
# =============================================================================
ROBOT_CX = 12.0
ROBOT_CY = 94.0
HEADING_DEG = 90.0

HALF_W = 17.75 / 2.0  # 8.875" across heading (along X axis at 90°)
HALF_L = 16.50 / 2.0  # 8.250" along heading (along Y axis at 90°)

for x in range(0, 49):
    px, _ = to_px(x, 72.0)
    is_tile_seam = (x in [0, 24, 48])
    is_highlight = (x == int(ROBOT_CX))

    if is_tile_seam:
        draw.line([px, MARGIN_TOP, px, MARGIN_TOP + FIELD_SIZE_PX], fill="#475569", width=2)
    elif x % 6 == 0:
        draw.line([px, MARGIN_TOP, px, MARGIN_TOP + FIELD_SIZE_PX], fill="#1e2433", width=1)

    tick_len = 16 if is_tile_seam else (12 if x % 6 == 0 else 6)
    tick_color = "#f43f5e" if is_highlight else ("#f8fafc" if is_tile_seam else "#64748b")
    draw.line([px, MARGIN_TOP + FIELD_SIZE_PX, px, MARGIN_TOP + FIELD_SIZE_PX + tick_len], fill=tick_color, width=2 if is_tile_seam or is_highlight else 1)
    draw.line([px, MARGIN_TOP, px, MARGIN_TOP - tick_len], fill=tick_color, width=2 if is_tile_seam or is_highlight else 1)

    lbl_color = "#f43f5e" if is_highlight else ("#ffffff" if is_tile_seam else "#94a3b8")
    y_offset = 20 if (x % 2 == 0) else 38
    draw.text((px - 9, MARGIN_TOP + FIELD_SIZE_PX + y_offset), str(x), fill=lbl_color)

for y in range(72, 121):
    _, py = to_px(0.0, y)
    is_tile_seam = (y in [72, 96, 120])
    is_highlight = (y == int(ROBOT_CY))

    if is_tile_seam:
        draw.line([MARGIN_LEFT, py, MARGIN_LEFT + FIELD_SIZE_PX, py], fill="#475569", width=2)
    elif y % 6 == 0:
        draw.line([MARGIN_LEFT, py, MARGIN_LEFT + FIELD_SIZE_PX, py], fill="#1e2433", width=1)

    tick_len = 16 if is_tile_seam else (12 if y % 6 == 0 else 6)
    tick_color = "#f43f5e" if is_highlight else ("#f8fafc" if is_tile_seam else "#64748b")
    draw.line([MARGIN_LEFT - tick_len, py, MARGIN_LEFT, py], fill=tick_color, width=2 if is_tile_seam or is_highlight else 1)
    draw.line([MARGIN_LEFT + FIELD_SIZE_PX, py, MARGIN_LEFT + FIELD_SIZE_PX + tick_len, py], fill=tick_color, width=2 if is_tile_seam or is_highlight else 1)

    lbl_color = "#f43f5e" if is_highlight else ("#ffffff" if is_tile_seam else "#94a3b8")
    draw.text((MARGIN_LEFT - tick_len - 28, py - 6), str(y), fill=lbl_color)

# Perimeter Wall Line (Left edge X = 0")
wall_px, _ = to_px(0.0, 72.0)
draw.line([wall_px, MARGIN_TOP, wall_px, MARGIN_TOP + FIELD_SIZE_PX], fill="#cbd5e1", width=5)
draw.text((wall_px + 12, MARGIN_TOP + 18), "Perimeter Wall Glass (X = 0\")", fill="#cbd5e1")

# =============================================================================
# 3. Red Park Zone (Tile 25 Left Half: X: 0..12", Y: 96..120")
# =============================================================================
rpx1, rpy1 = to_px(0.0, 120.0)
rpx2, rpy2 = to_px(12.0, 96.0)
draw.rectangle([rpx1, rpy1, rpx2, rpy2], fill="#441a1a", outline="#e53935", width=4)
draw.text((rpx1 + 20, rpy1 + 35), "RED PARK ZONE\nTile 25 Left Half\nX: 0\" to 12\"\nY: 96\" to 120\"\n(12\" W x 24\" H)", fill="#f87171")

# =============================================================================
# 4. Robot at (X = 12.0", Y = 94.0", Heading = 90.0°) with 17.75" W x 16.5" L
# =============================================================================
r_cx, r_cy = to_px(ROBOT_CX, ROBOT_CY)

# At 90° heading (facing North):
# Local X (+/- 8.875") maps to Field X (+/- 8.875"):
# Robot X span: 12.0 - 8.875 = 3.125" to 12.0 + 8.875 = 20.875" (Centered on X=12 line)
# Local Y (+/- 8.250") maps to Field Y (+/- 8.250"):
# Robot Y span: 94.0 - 8.25 = 85.750" to 94.0 + 8.25 = 102.250"
rad = math.radians(HEADING_DEG)
cos_h = math.cos(rad)
sin_h = math.sin(rad)

hw_px = HALF_W * SCALE # 8.875 * 30 = 266.25 px
hl_px = HALF_L * SCALE # 8.250 * 30 = 247.50 px

corners = [
    (+hw_px, +hl_px),
    (+hw_px, -hl_px),
    (-hw_px, -hl_px),
    (-hw_px, +hl_px)
]
poly = []
for lx, ly in corners:
    px = r_cx + (lx * cos_h - ly * sin_h)
    py = r_cy - (lx * sin_h + ly * cos_h)
    poly.append((px, py))

draw.polygon(poly, fill="#4a151b", outline="#f43f5e", width=4)

# Heading arrow pointing North (90°)
draw.polygon([
    (r_cx, r_cy - hl_px - 28),
    (r_cx - 15, r_cy - hl_px),
    (r_cx + 15, r_cy - hl_px)
], fill="#ffff00")
draw.text((r_cx - 55, r_cy - hl_px - 45), "HEADING: 90° (North)", fill="#ffff00")

# Center Marker (12, 94)
draw.ellipse([r_cx - 8, r_cy - 8, r_cx + 8, r_cy + 8], fill="#38bdf8")
draw.text((r_cx - 75, r_cy + 15), "Robot Center (12\", 94\")", fill="#ffffff")

# Draw Pinpoint Computer (mounted rear at local Y = -7.0" -> South in 90° heading -> Y = 94 - 7.0 = 87.0")
pp_x, pp_y = to_px(ROBOT_CX, ROBOT_CY - 7.0)
draw.rectangle([pp_x - 45, pp_y - 18, pp_x + 45, pp_y + 18], fill="#1e293b", outline="#ec4899", width=2)
draw.text((pp_x - 38, pp_y - 7), "Pinpoint Computer", fill="#ec4899")

# Tracking Pods (Offsets: X-Pod = 8.0" Left, Y-Pod = 8.0" Right, both 1.5" rear):
# In 90° heading, Left is West (-X = 12 - 8.0 = 4.0"), Right is East (+X = 12 + 8.0 = 20.0")
xpod_x, xpod_y = to_px(ROBOT_CX - 8.0, ROBOT_CY - 1.5)
draw.rectangle([xpod_x - 8, xpod_y - 20, xpod_x + 8, xpod_y + 20], fill="#ec4899")
draw.text((xpod_x - 55, xpod_y - 8), "X-Pod", fill="#ec4899")

ypod_x, ypod_y = to_px(ROBOT_CX + 8.0, ROBOT_CY - 1.5)
draw.rectangle([ypod_x - 20, ypod_y - 8, ypod_x + 20, ypod_y + 8], fill="#06b6d4")
draw.text((ypod_x + 15, ypod_y - 8), "Y-Pod", fill="#06b6d4")

# Crosshair guidelines from axis ticks directly to Robot Center (12, 94)
draw.line([to_px(0.0, 94.0)[0], r_cy, to_px(24.0, 94.0)[0], r_cy], fill="#f43f5e", width=1)
draw.line([r_cx, to_px(12.0, 72.0)[1], r_cx, to_px(12.0, 110.0)[1]], fill="#f43f5e", width=1)

# Dimension Lines:
# 1. Lateral Width (17.75" across X axis)
dim_y_px = to_px(ROBOT_CX, ROBOT_CY - 8.25 - 1.8)[1]
rx_left_px, _ = to_px(12.0 - 8.875, 94.0)
rx_right_px, _ = to_px(12.0 + 8.875, 94.0)
draw.line([rx_left_px, dim_y_px, rx_right_px, dim_y_px], fill="#fbbf24", width=3)
draw.line([rx_left_px, dim_y_px - 8, rx_left_px, dim_y_px + 8], fill="#fbbf24", width=3)
draw.line([rx_right_px, dim_y_px - 8, rx_right_px, dim_y_px + 8], fill="#fbbf24", width=3)
draw.text((r_cx - 55, dim_y_px + 12), "17.75\" Chassis Width", fill="#fbbf24")

# 2. Longitudinal Length (16.50" along Y axis)
dim_x_px = rx_right_px + 25
ry_top_px = to_px(12.0, 94.0 + 8.25)[1]
ry_bot_px = to_px(12.0, 94.0 - 8.25)[1]
draw.line([dim_x_px, ry_top_px, dim_x_px, ry_bot_px], fill="#fbbf24", width=3)
draw.line([dim_x_px - 8, ry_top_px, dim_x_px + 8, ry_top_px], fill="#fbbf24", width=3)
draw.line([dim_x_px - 8, ry_bot_px, dim_x_px + 8, ry_bot_px], fill="#fbbf24", width=3)
draw.text((dim_x_px + 12, r_cy - 8), "16.50\" Length", fill="#fbbf24")

# 3. Clearance to Left Wall (Left Edge at 3.125" to Wall at 0.0" -> 3.125" buffer!)
draw.line([wall_px, r_cy, rx_left_px, r_cy], fill="#a3e635", width=3)
draw.text((wall_px + 8, r_cy - 20), "3.125\" Buffer to Glass", fill="#a3e635")

# 4. Y Span Labels:
# Bottom edge: 85.750" (inside Tile 19)
# Top edge: 102.250" (inside Tile 25)
draw.text((r_cx + 100, ry_top_px - 14), "Front Edge: Y = 102.25\" (Tile 25)", fill="#4ade80")
draw.text((r_cx + 100, ry_bot_px + 6), "Rear Edge: Y = 85.75\" (Tile 19)", fill="#f87171")

# Header Title & Footnote
draw.text((MARGIN_LEFT, 22), "RED ALLIANCE PARK AT (X = 12.0\", Y = 94.0\", HEADING = 90°)", fill="#ffffff")
draw.text((MARGIN_LEFT, 45), "Robot Footprint: 17.75\" Wide x 16.50\" Long | Center: (12\", 94\") | Point-Reflected Mirror of Blue (132, 50)", fill="#94a3b8")

output_path = "C:/Users/smcev/StudioProjects/Quickstart/red_park_12_94_preview.png"
im_resized = im.resize((1100, 1100), Image.Resampling.LANCZOS)
im_resized.save(output_path)
print(f"Diagram saved to: {output_path}")
