import math
from PIL import Image, ImageDraw

# Visualization of Tiles 11, 12, 17, 18 with accurate robot dimensions:
# Width = 17.75" (lateral across heading), Length = 16.50" (longitudinal along heading)
# Heading = 270.0° (facing South / -Y):
# - Robot Forward/Backward is along Y (span = 16.50", half-length = 8.25")
# - Robot Left/Right is along X (span = 17.75", half-width = 8.875")

FIELD_SIZE_PX = 1440
SCALE = FIELD_SIZE_PX / 48.0  # 30 px per inch

MARGIN_LEFT = 110
MARGIN_RIGHT = 60
MARGIN_TOP = 80
MARGIN_BOTTOM = 90

CANVAS_W = MARGIN_LEFT + FIELD_SIZE_PX + MARGIN_RIGHT
CANVAS_H = MARGIN_TOP + FIELD_SIZE_PX + MARGIN_BOTTOM

def to_px(x_in, y_in):
    px = MARGIN_LEFT + (x_in - 96.0) * SCALE
    py = MARGIN_TOP + (72.0 - y_in) * SCALE
    return px, py

im = Image.new("RGB", (CANVAS_W, CANVAS_H), "#0b0d13")
draw = ImageDraw.Draw(im)

# =============================================================================
# 1. 4 Field Tiles (2x2 Grid)
# =============================================================================
# Tile 17: (96..120, 48..72)
x1, y1 = to_px(96.0, 72.0)
x2, y2 = to_px(120.0, 48.0)
draw.rectangle([x1, y1, x2, y2], fill="#161922", outline="#2e3547", width=2)
draw.text((x1 + 25, y1 + 25), "TILE 17\n(X: 96\" to 120\", Y: 48\" to 72\")", fill="#475569")

# Tile 18: (120..144, 48..72)
x1, y1 = to_px(120.0, 72.0)
x2, y2 = to_px(144.0, 48.0)
draw.rectangle([x1, y1, x2, y2], fill="#1b1f2b", outline="#2e3547", width=2)
draw.text((x1 + 25, y1 + 25), "TILE 18\n(X: 120\" to 144\", Y: 48\" to 72\")", fill="#475569")

# Tile 11: (96..120, 24..48)
x1, y1 = to_px(96.0, 48.0)
x2, y2 = to_px(120.0, 24.0)
draw.rectangle([x1, y1, x2, y2], fill="#1b1f2b", outline="#2e3547", width=2)
draw.text((x1 + 25, y1 + 25), "TILE 11\n(X: 96\" to 120\", Y: 24\" to 48\")", fill="#475569")

# Tile 12: (120..144, 24..48) - Contains Blue Park Zone
x1, y1 = to_px(120.0, 48.0)
x2, y2 = to_px(144.0, 24.0)
draw.rectangle([x1, y1, x2, y2], fill="#161922", outline="#2e3547", width=2)
draw.text((x1 + 25, y1 + 25), "TILE 12\n(X: 120\" to 144\", Y: 24\" to 48\")", fill="#475569")

# =============================================================================
# 2. Every Single Inch Tick + Number (X: 96..144, Y: 24..72)
# =============================================================================
# Robot Center Pose: (X = 132.0, Y = 50.0)
ROBOT_CX = 132.0
ROBOT_CY = 50.0
HEADING_DEG = 270.0

HALF_W = 17.75 / 2.0  # 8.875" across heading (along X axis at 270°)
HALF_L = 16.50 / 2.0  # 8.250" along heading (along Y axis at 270°)

for x in range(96, 145):
    px, _ = to_px(x, 24.0)
    is_tile_seam = (x in [96, 120, 144])
    is_highlight = (x == int(ROBOT_CX))

    if is_tile_seam:
        draw.line([px, MARGIN_TOP, px, MARGIN_TOP + FIELD_SIZE_PX], fill="#475569", width=2)
    elif x % 6 == 0:
        draw.line([px, MARGIN_TOP, px, MARGIN_TOP + FIELD_SIZE_PX], fill="#1e2433", width=1)

    tick_len = 16 if is_tile_seam else (12 if x % 6 == 0 else 6)
    tick_color = "#38bdf8" if is_highlight else ("#f8fafc" if is_tile_seam else "#64748b")
    draw.line([px, MARGIN_TOP + FIELD_SIZE_PX, px, MARGIN_TOP + FIELD_SIZE_PX + tick_len], fill=tick_color, width=2 if is_tile_seam or is_highlight else 1)
    draw.line([px, MARGIN_TOP, px, MARGIN_TOP - tick_len], fill=tick_color, width=2 if is_tile_seam or is_highlight else 1)

    lbl_color = "#38bdf8" if is_highlight else ("#ffffff" if is_tile_seam else "#94a3b8")
    y_offset = 20 if (x % 2 == 0) else 38
    draw.text((px - 9, MARGIN_TOP + FIELD_SIZE_PX + y_offset), str(x), fill=lbl_color)

for y in range(24, 73):
    _, py = to_px(96.0, y)
    is_tile_seam = (y in [24, 48, 72])
    is_highlight = (y == int(ROBOT_CY))

    if is_tile_seam:
        draw.line([MARGIN_LEFT, py, MARGIN_LEFT + FIELD_SIZE_PX, py], fill="#475569", width=2)
    elif y % 6 == 0:
        draw.line([MARGIN_LEFT, py, MARGIN_LEFT + FIELD_SIZE_PX, py], fill="#1e2433", width=1)

    tick_len = 16 if is_tile_seam else (12 if y % 6 == 0 else 6)
    tick_color = "#38bdf8" if is_highlight else ("#f8fafc" if is_tile_seam else "#64748b")
    draw.line([MARGIN_LEFT - tick_len, py, MARGIN_LEFT, py], fill=tick_color, width=2 if is_tile_seam or is_highlight else 1)
    draw.line([MARGIN_LEFT + FIELD_SIZE_PX, py, MARGIN_LEFT + FIELD_SIZE_PX + tick_len, py], fill=tick_color, width=2 if is_tile_seam or is_highlight else 1)

    lbl_color = "#38bdf8" if is_highlight else ("#ffffff" if is_tile_seam else "#94a3b8")
    draw.text((MARGIN_LEFT - tick_len - 28, py - 6), str(y), fill=lbl_color)

# Perimeter Wall Line (X = 144")
wall_px, _ = to_px(144.0, 48.0)
draw.line([wall_px, MARGIN_TOP, wall_px, MARGIN_TOP + FIELD_SIZE_PX], fill="#cbd5e1", width=5)
draw.text((wall_px - 210, MARGIN_TOP + 18), "Perimeter Wall Glass (X = 144\")", fill="#cbd5e1")

# =============================================================================
# 3. Blue Park Zone in Tile 12 (Right-Half: X: 132..144", Y: 24..48")
# =============================================================================
bpx1, bpy1 = to_px(132.0, 48.0)
bpx2, bpy2 = to_px(144.0, 24.0)
draw.rectangle([bpx1, bpy1, bpx2, bpy2], fill="#142644", outline="#1e88e5", width=4)
draw.text((bpx1 + 20, bpy1 + 35), "BLUE PARK ZONE\nTile 12 Right Half\nX: 132\" to 144\"\nY: 24\" to 48\"\n(12\" W x 24\" H)", fill="#60a5fa")

# =============================================================================
# 4. Robot at (X = 132.0", Y = 50.0", Heading = 270.0°) with 17.75" W x 16.5" L
# =============================================================================
r_cx, r_cy = to_px(ROBOT_CX, ROBOT_CY)

# At 270° heading (facing South):
# Local X (+/- 8.875") maps to Field X (+/- 8.875"):
# Robot X span: 132.0 - 8.875 = 123.125" to 132.0 + 8.875 = 140.875"
# Local Y (+/- 8.250") maps to Field Y (+/- 8.250"):
# Robot Y span: 50.0 - 8.25 = 41.750" to 50.0 + 8.25 = 58.250"
rad = math.radians(HEADING_DEG)
cos_h = math.cos(rad)
sin_h = math.sin(rad)

# 4 corners in robot local frame (Width along local X, Length along local Y)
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

draw.polygon(poly, fill="#1e3a5f", outline="#38bdf8", width=4)

# Heading arrow pointing South (270°)
draw.polygon([
    (r_cx, r_cy + hl_px + 28),
    (r_cx - 15, r_cy + hl_px),
    (r_cx + 15, r_cy + hl_px)
], fill="#ffff00")
draw.text((r_cx - 55, r_cy + hl_px + 35), "HEADING: 270° (South)", fill="#ffff00")

# Center Marker (132, 50)
draw.ellipse([r_cx - 8, r_cy - 8, r_cx + 8, r_cy + 8], fill="#ef4444")
draw.text((r_cx - 85, r_cy - 28), "Robot Center (132\", 50\")", fill="#ffffff")

# Draw Pinpoint Computer (mounted rear at local Y = -7.0" -> Field Y = 50 + 7.0 = 57.0")
pp_x, pp_y = to_px(ROBOT_CX, ROBOT_CY + 7.0)
draw.rectangle([pp_x - 45, pp_y - 18, pp_x + 45, pp_y + 18], fill="#1e293b", outline="#ec4899", width=2)
draw.text((pp_x - 38, pp_y - 7), "Pinpoint Computer", fill="#ec4899")

# Tracking Pods (Offsets: X-Pod = 8.0" Left, Y-Pod = 8.0" Right, both 1.5" rear):
# In 270° heading, Left is East (+X = 132 + 8.0 = 140.0" or 132 - 8.0 = 124.0")
xpod_x, xpod_y = to_px(ROBOT_CX - 8.0, ROBOT_CY + 1.5)
draw.rectangle([xpod_x - 8, xpod_y - 20, xpod_x + 8, xpod_y + 20], fill="#ec4899")
draw.text((xpod_x - 55, xpod_y - 8), "X-Pod", fill="#ec4899")

ypod_x, ypod_y = to_px(ROBOT_CX + 8.0, ROBOT_CY + 1.5)
draw.rectangle([ypod_x - 20, ypod_y - 8, ypod_x + 20, ypod_y + 8], fill="#06b6d4")
draw.text((ypod_x + 15, ypod_y - 8), "Y-Pod", fill="#06b6d4")

# Crosshair guidelines from axis ticks directly to Robot Center (132, 50)
draw.line([to_px(132.0, 24.0)[0], r_cy, to_px(144.0, 24.0)[0], r_cy], fill="#38bdf8", width=1)
draw.line([r_cx, to_px(96.0, 24.0)[1], r_cx, to_px(96.0, 60.0)[1]], fill="#38bdf8", width=1)

# Dimension Lines for Updated Dimensions:
# 1. Lateral Width (17.75" across X axis)
dim_y_px = to_px(ROBOT_CX, ROBOT_CY + 8.25 + 1.8)[1]
rx_left_px, _ = to_px(132.0 - 8.875, 50.0)
rx_right_px, _ = to_px(132.0 + 8.875, 50.0)
draw.line([rx_left_px, dim_y_px, rx_right_px, dim_y_px], fill="#fbbf24", width=3)
draw.line([rx_left_px, dim_y_px - 8, rx_left_px, dim_y_px + 8], fill="#fbbf24", width=3)
draw.line([rx_right_px, dim_y_px - 8, rx_right_px, dim_y_px + 8], fill="#fbbf24", width=3)
draw.text((r_cx - 55, dim_y_px - 22), "17.75\" Chassis Width", fill="#fbbf24")

# 2. Longitudinal Length (16.50" along Y axis)
dim_x_px = rx_left_px - 25
ry_top_px = to_px(132.0, 50.0 + 8.25)[1]
ry_bot_px = to_px(132.0, 50.0 - 8.25)[1]
draw.line([dim_x_px, ry_top_px, dim_x_px, ry_bot_px], fill="#fbbf24", width=3)
draw.line([dim_x_px - 8, ry_top_px, dim_x_px + 8, ry_top_px], fill="#fbbf24", width=3)
draw.line([dim_x_px - 8, ry_bot_px, dim_x_px + 8, ry_bot_px], fill="#fbbf24", width=3)
draw.text((dim_x_px - 145, r_cy - 8), "16.50\" Length", fill="#fbbf24")

# 3. Clearance to Wall (Right Edge at 140.875" to Wall at 144.0" -> 3.125" buffer!)
draw.line([rx_right_px, r_cy, wall_px, r_cy], fill="#a3e635", width=3)
draw.text((rx_right_px + 8, r_cy - 20), "3.125\" Buffer to Glass", fill="#a3e635")

# 4. Y Span Labels:
# Bottom edge: 41.750" (inside Tile 12)
# Top edge: 58.250" (inside Tile 18)
draw.text((r_cx + 100, ry_top_px - 16), "Rear Edge: Y = 58.25\" (Tile 18)", fill="#f87171")
draw.text((r_cx + 100, ry_bot_px + 6), "Front Edge: Y = 41.75\" (Tile 12)", fill="#4ade80")

# Header Title & Footnote
draw.text((MARGIN_LEFT, 22), "BLUE ALLIANCE PARK AT (X = 132.0\", Y = 50.0\", HEADING = 270°)", fill="#ffffff")
draw.text((MARGIN_LEFT, 45), "Robot Footprint: 17.75\" Wide x 16.50\" Long | Center: (132\", 50\") | Every Inch Ticked & Numbered", fill="#94a3b8")

output_path = "C:/Users/smcev/StudioProjects/Quickstart/blue_park_132_50_preview.png"
im_resized = im.resize((1100, 1100), Image.Resampling.LANCZOS)
im_resized.save(output_path)
print(f"Diagram saved to: {output_path}")
