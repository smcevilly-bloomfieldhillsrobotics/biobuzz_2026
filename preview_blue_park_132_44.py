import math
from PIL import Image, ImageDraw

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

# Tile 12: (120..144, 24..48)
x1, y1 = to_px(120.0, 48.0)
x2, y2 = to_px(144.0, 24.0)
draw.rectangle([x1, y1, x2, y2], fill="#161922", outline="#2e3547", width=2)
draw.text((x1 + 25, y1 + 25), "TILE 12\n(X: 120\" to 144\", Y: 24\" to 48\")", fill="#475569")

# =============================================================================
# 2. Grid lines & Every Single Inch Tick + Number (96 to 144 & 24 to 72)
# =============================================================================
# X-Axis: 96 to 144
for x in range(96, 145):
    px, _ = to_px(x, 24.0)
    is_tile_seam = (x in [96, 120, 144])
    is_highlight = (x == 132)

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

# Y-Axis: 24 to 72
for y in range(24, 73):
    _, py = to_px(96.0, y)
    is_tile_seam = (y in [24, 48, 72])
    is_highlight = (y == 44)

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
# 4. Robot Parked at UPDATED (X = 132.0", Y = 44.0", Heading = 270.0°)
# =============================================================================
rx, ry = 132.0, 44.0
heading_deg = 270.0
r_cx, r_cy = to_px(rx, ry)
half_size = 9.0 * SCALE # 9.0" half-width of 18" robot = 270 px

rad = math.radians(heading_deg)
cos_h = math.cos(rad)
sin_h = math.sin(rad)

corners = [
    (+half_size, +half_size),
    (+half_size, -half_size),
    (-half_size, -half_size),
    (-half_size, +half_size)
]
poly = []
for lx, ly in corners:
    px = r_cx + (lx * cos_h - ly * sin_h)
    py = r_cy - (lx * sin_h + ly * cos_h)
    poly.append((px, py))

draw.polygon(poly, fill="#1e3a5f", outline="#38bdf8", width=4)

# Heading arrow pointing South (270°)
draw.polygon([
    (r_cx, r_cy + half_size + 28),
    (r_cx - 15, r_cy + half_size),
    (r_cx + 15, r_cy + half_size)
], fill="#ffff00")
draw.text((r_cx - 55, r_cy + half_size + 35), "HEADING: 270° (South)", fill="#ffff00")

# Center Marker (132, 44)
draw.ellipse([r_cx - 8, r_cy - 8, r_cx + 8, r_cy + 8], fill="#ef4444")
draw.text((r_cx - 85, r_cy - 30), "Robot Center (132\", 44\")", fill="#ffffff")

# Draw Pinpoint Computer (mounted rear at local Y = -7.5" -> North in 270° heading -> Y = 44 + 7.5 = 51.5")
pp_x, pp_y = to_px(rx, ry + 7.5)
draw.rectangle([pp_x - 45, pp_y - 20, pp_x + 45, pp_y + 20], fill="#1e293b", outline="#ec4899", width=2)
draw.text((pp_x - 38, pp_y - 8), "Pinpoint Computer", fill="#ec4899")

# Tracking Pods
xpod_x, xpod_y = to_px(rx - 8.0, ry + 1.5)
draw.rectangle([xpod_x - 8, xpod_y - 22, xpod_x + 8, xpod_y + 22], fill="#ec4899")
draw.text((xpod_x - 55, xpod_y - 8), "X-Pod", fill="#ec4899")

ypod_x, ypod_y = to_px(rx + 8.0, ry + 1.5)
draw.rectangle([ypod_x - 22, ypod_y - 8, ypod_x + 22, ypod_y + 8], fill="#06b6d4")
draw.text((ypod_x + 15, ypod_y - 8), "Y-Pod", fill="#06b6d4")

# Crosshair guidelines from axis ticks directly to Robot Center (132, 44)
draw.line([to_px(132.0, 24.0)[0], r_cy, to_px(144.0, 24.0)[0], r_cy], fill="#38bdf8", width=1)
draw.line([r_cx, to_px(96.0, 24.0)[1], r_cx, to_px(96.0, 56.0)[1]], fill="#38bdf8", width=1)

# Clearance Dimension Labels:
# 1. Right wall clearance: From robot right edge (132 + 9 = 141") to wall (144"): 3.0 inches buffer!
edge_right_px, _ = to_px(141.0, 44.0)
draw.line([edge_right_px, r_cy, wall_px, r_cy], fill="#fbbf24", width=3)
draw.text((edge_right_px + 8, r_cy - 20), "3\" Buffer to Wall", fill="#fbbf24")

# 2. Left edge: X = 132 - 9 = 123" (Safely inside Tile 12, 3" from Tile 11 seam at X=120)
edge_left_px, _ = to_px(123.0, 44.0)
seam_120_px, _ = to_px(120.0, 44.0)
draw.line([seam_120_px, r_cy, edge_left_px, r_cy], fill="#a78bfa", width=2)
draw.text((seam_120_px + 8, r_cy - 20), "3\" from Seam", fill="#a78bfa")

# 3. Y Span: Bottom edge Y = 44 - 9 = 35", Top edge Y = 44 + 9 = 53"
draw.text((r_cx - 150, to_px(132.0, 53.0)[1] - 22), "Top Edge: Y = 53\" (Tile 18)", fill="#f87171")
draw.text((r_cx - 150, to_px(132.0, 35.0)[1] + 8), "Bottom Edge: Y = 35\" (Tile 12)", fill="#4ade80")

# Header Title & Footnote
draw.text((MARGIN_LEFT, 25), "BLUE ALLIANCE PARK AT (X = 132.0\", Y = 44.0\", HEADING = 270°)", fill="#ffffff")
draw.text((MARGIN_LEFT, 48), "Robot Footprint: 18\"x18\" | Spans X: 123\" to 141\" (Centered on X=132 line), Y: 35\" to 53\"", fill="#94a3b8")

output_path = "C:/Users/smcev/StudioProjects/Quickstart/blue_park_132_44_preview.png"
# Scale down slightly to 1100x1100 so it opens easily
im_resized = im.resize((1100, 1100), Image.Resampling.LANCZOS)
im_resized.save(output_path)
print(f"Diagram saved to: {output_path}")
