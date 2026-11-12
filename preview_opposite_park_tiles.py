import math
from PIL import Image, ImageDraw

# Visualization showing both Red (Tile 25) and Blue (Tile 12) Opposite Park Positions side by side
# with single-inch tick marks and number labels!

CANVAS_W = 1800
CANVAS_H = 1000

im = Image.new("RGB", (CANVAS_W, CANVAS_H), "#0b0d13")
draw = ImageDraw.Draw(im)

# Grid scale: 24 inches * 32 px/in = 768 px
TILE_SIZE_PX = 768
SCALE = TILE_SIZE_PX / 24.0  # 32 px per inch

# Robot dimensions: Width = 17.75" (half 8.875"), Length = 16.50" (half 8.25")
HALF_W_PX = (17.75 / 2.0) * SCALE
HALF_L_PX = (16.50 / 2.0) * SCALE

# =============================================================================
# LEFT PANEL: RED TILE 25 (X: 0..24", Y: 96..120")
# Robot parking touching Top Half of Tile 25 (Y: 108..120")
# Center candidate: X = 12.0", Y = 104.0" (or Y = 106.0")
# =============================================================================
RED_OFFSET_X = 90
RED_OFFSET_Y = 110

def red_to_px(x_in, y_in):
    px = RED_OFFSET_X + (x_in - 0.0) * SCALE
    py = RED_OFFSET_Y + (120.0 - y_in) * SCALE
    return px, py

# Draw Tile 25 boundary
rx1, ry1 = red_to_px(0.0, 120.0)
rx2, ry2 = red_to_px(24.0, 96.0)
draw.rectangle([rx1, ry1, rx2, ry2], fill="#161922", outline="#475569", width=2)

# Y = 108" Halfway line
_, r_y_half = red_to_px(0.0, 108.0)
draw.line([rx1, r_y_half, rx2, r_y_half], fill="#fbbf24", width=2)
draw.text((rx1 + 10, r_y_half - 18), "Y = 108\" (Tile 25 Halfway Mark)", fill="#fbbf24")

# Highlight Top Half (Y: 108..120")
draw.rectangle([rx1, ry1, rx2, r_y_half], fill="#2a1419", outline="#ef4444", width=2)
draw.text((rx1 + 15, ry1 + 20), "RED TILE 25 TOP HALF (Y: 108\" to 120\")\n* Target zone to touch for Opposite Auto", fill="#f87171")
draw.text((rx1 + 15, r_y_half + 20), "Bottom Half (Y: 96\" to 108\")", fill="#64748b")

# Ticks for Red Tile 25:
# X from 0 to 24
for x in range(0, 25):
    px, _ = red_to_px(x, 96.0)
    is_major = (x % 6 == 0)
    tick_len = 12 if is_major else 6
    tick_col = "#38bdf8" if x == 12 else ("#ffffff" if is_major else "#64748b")
    draw.line([px, ry2, px, ry2 + tick_len], fill=tick_col, width=2 if is_major else 1)
    draw.line([px, ry1, px, ry1 - tick_len], fill=tick_col, width=2 if is_major else 1)
    draw.text((px - 8, ry2 + tick_len + 4), str(x), fill=tick_col)

# Y from 96 to 120
for y in range(96, 121):
    _, py = red_to_px(0.0, y)
    is_major = (y % 6 == 0)
    tick_len = 12 if is_major else 6
    tick_col = "#38bdf8" if y in [104, 106, 108] else ("#ffffff" if is_major else "#64748b")
    draw.line([rx1 - tick_len, py, rx1, py], fill=tick_col, width=2 if is_major else 1)
    draw.line([rx2, py, rx2 + tick_len, py], fill=tick_col, width=2 if is_major else 1)
    draw.text((rx1 - tick_len - 28, py - 6), str(y), fill=tick_col)

# Perimeter Wall line at X = 0"
draw.line([rx1, ry1, rx1, ry2], fill="#cbd5e1", width=5)
draw.text((rx1 + 8, ry2 - 25), "Left Wall (X = 0\")", fill="#cbd5e1")

# Draw Robot parked touching top half: Center at X = 12.0", Y = 104.0" (Heading = 270°)
# Robot length is 16.5" (half = 8.25"):
# Top edge (rear): 104.0 + 8.25 = 112.25" -> TOUCHES TOP HALF (above 108") by 4.25"!
# Bottom edge (front): 104.0 - 8.25 = 95.75"
r_bot_x, r_bot_y = red_to_px(12.0, 104.0)
draw.rectangle([r_bot_x - HALF_W_PX, r_bot_y - HALF_L_PX, r_bot_x + HALF_W_PX, r_bot_y + HALF_L_PX], fill="#4a151b", outline="#f43f5e", width=3)
draw.ellipse([r_bot_x - 6, r_bot_y - 6, r_bot_x + 6, r_bot_y + 6], fill="#38bdf8")
draw.text((r_bot_x - 70, r_bot_y - 8), "Robot Center\n(X=12\", Y=104\")", fill="#ffffff")
draw.text((r_bot_x - 70, r_bot_y - HALF_L_PX - 20), "Rear Edge: Y = 112.25\" (Inside Top Half!)", fill="#4ade80")
draw.text((r_bot_x - 70, r_bot_y + HALF_L_PX + 6), "Front Edge: Y = 95.75\"", fill="#94a3b8")

draw.text((RED_OFFSET_X, 35), "RED OPPOSITE AUTO: TILE 25 PARK", fill="#ffffff")
draw.text((RED_OFFSET_X, 60), "Center: X = 12.0\", Y = 104.0\" (Rear crosses Y=108\" into Top Half)", fill="#f87171")


# =============================================================================
# RIGHT PANEL: BLUE TILE 12 (X: 120..144", Y: 24..48")
# Flipped concept: touching Bottom Half of Tile 12 (Y: 24..36") instead of top half
# Center candidate: X = 132.0", Y = 40.0" (Heading = 90°)
# Robot length is 16.5" (half = 8.25"):
# Front edge: 40 + 8.25 = 48.25"
# Bottom edge (rear): 40 - 8.25 = 31.75" -> TOUCHES BOTTOM HALF (below 36") by 4.25"!
# =============================================================================
BLUE_OFFSET_X = 960
BLUE_OFFSET_Y = 110

def blue_to_px(x_in, y_in):
    px = BLUE_OFFSET_X + (x_in - 120.0) * SCALE
    py = BLUE_OFFSET_Y + (48.0 - y_in) * SCALE
    return px, py

# Draw Tile 12 boundary
bx1, by1 = blue_to_px(120.0, 48.0)
bx2, by2 = blue_to_px(144.0, 24.0)
draw.rectangle([bx1, by1, bx2, by2], fill="#161922", outline="#475569", width=2)

# Y = 36" Halfway line
_, b_y_half = blue_to_px(120.0, 36.0)
draw.line([bx1, b_y_half, bx2, b_y_half], fill="#fbbf24", width=2)
draw.text((bx1 + 10, b_y_half - 18), "Y = 36\" (Tile 12 Halfway Mark)", fill="#fbbf24")

# Highlight Bottom Half (Y: 24..36")
draw.rectangle([bx1, b_y_half, bx2, by2], fill="#142644", outline="#3b82f6", width=2)
draw.text((bx1 + 15, b_y_half + 20), "BLUE TILE 12 BOTTOM HALF (Y: 24\" to 36\")\n* Target zone to touch for Opposite Auto", fill="#60a5fa")
draw.text((bx1 + 15, by1 + 20), "Top Half (Y: 36\" to 48\")", fill="#64748b")

# Ticks for Blue Tile 12:
# X from 120 to 144
for x in range(120, 145):
    px, _ = blue_to_px(x, 24.0)
    is_major = (x % 6 == 0)
    tick_len = 12 if is_major else 6
    tick_col = "#38bdf8" if x == 132 else ("#ffffff" if is_major else "#64748b")
    draw.line([px, by2, px, by2 + tick_len], fill=tick_col, width=2 if is_major else 1)
    draw.line([px, by1, px, by1 - tick_len], fill=tick_col, width=2 if is_major else 1)
    draw.text((px - 14, by2 + tick_len + 4), str(x), fill=tick_col)

# Y from 24 to 48
for y in range(24, 49):
    _, py = blue_to_px(120.0, y)
    is_major = (y % 6 == 0)
    tick_len = 12 if is_major else 6
    tick_col = "#38bdf8" if y in [36, 40] else ("#ffffff" if is_major else "#64748b")
    draw.line([bx1 - tick_len, py, bx1, py], fill=tick_col, width=2 if is_major else 1)
    draw.line([bx2, py, bx2 + tick_len, py], fill=tick_col, width=2 if is_major else 1)
    draw.text((bx1 - tick_len - 28, py - 6), str(y), fill=tick_col)

# Perimeter Wall line at X = 144"
draw.line([bx2, by1, bx2, by2], fill="#cbd5e1", width=5)
draw.text((bx2 - 160, by2 - 25), "Right Wall (X = 144\")", fill="#cbd5e1")

# Draw Robot parked touching bottom half: Center at X = 132.0", Y = 40.0" (Heading = 90°)
b_bot_x, b_bot_y = blue_to_px(132.0, 40.0)
draw.rectangle([b_bot_x - HALF_W_PX, b_bot_y - HALF_L_PX, b_bot_x + HALF_W_PX, b_bot_y + HALF_L_PX], fill="#1e3a5f", outline="#38bdf8", width=3)
draw.ellipse([b_bot_x - 6, b_bot_y - 6, b_bot_x + 6, b_bot_y + 6], fill="#ef4444")
draw.text((b_bot_x - 70, b_bot_y - 8), "Robot Center\n(X=132\", Y=40\")", fill="#ffffff")
draw.text((b_bot_x - 70, b_bot_y + HALF_L_PX + 6), "Rear Edge: Y = 31.75\" (Inside Bottom Half!)", fill="#4ade80")
draw.text((b_bot_x - 70, b_bot_y - HALF_L_PX - 20), "Front Edge: Y = 48.25\"", fill="#94a3b8")

draw.text((BLUE_OFFSET_X, 35), "BLUE OPPOSITE AUTO: TILE 12 PARK", fill="#ffffff")
draw.text((BLUE_OFFSET_X, 60), "Center: X = 132.0\", Y = 40.0\" (Rear crosses Y=36\" into Bottom Half)", fill="#60a5fa")

output_path = "C:/Users/smcev/StudioProjects/Quickstart/preview_opposite_park_ticks.png"
im.save(output_path)
print(f"Diagram saved to: {output_path}")
