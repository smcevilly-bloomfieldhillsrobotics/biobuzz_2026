import math
from PIL import Image, ImageDraw

# Visualization showing multiple tiles along the wall for better perspective and context:
#
# LEFT PANEL: RED TILES (Tiles 19, 25, 31) - Column 0 (X: 0 to 48", Y: 72 to 144")
#   - Tile 19: (0..24, 72..96)
#   - Tile 25: (0..24, 96..120)
#   - Tile 31: (0..24, 120..144) - Top Corner Tile!
#   - Plus Column 1 (Tiles 20, 26, 32) (X: 24..48") for breadth
#   - Robot Center at X = 12.0", Y = 126.0" (Spans Y: 117.75" to 134.25", crossing Tile 25 & 31 seam at Y=120)
#
# RIGHT PANEL: BLUE TILES (Tiles 6, 12, 18) - Column 5 (X: 96 to 144", Y: 0 to 72")
#   - Tile 6: (120..144, 0..24) - Bottom Corner Tile!
#   - Tile 12: (120..144, 24..48)
#   - Tile 18: (120..144, 48..72)
#   - Plus Column 4 (Tiles 5, 11, 17) (X: 96..120") for breadth
#   - Robot Center at X = 132.0", Y = 18.0" (Spans Y: 9.75" to 26.25", crossing Tile 6 & 12 seam at Y=24)

CANVAS_W = 1800
CANVAS_H = 1100

im = Image.new("RGB", (CANVAS_W, CANVAS_H), "#0b0d13")
draw = ImageDraw.Draw(im)

# Height of 72 inches scaled to 864 px (12 px per inch)
SCALE = 12.0

# Robot dimensions: Width = 17.75" (half 8.875"), Length = 16.50" (half 8.25")
HALF_W_PX = (17.75 / 2.0) * SCALE
HALF_L_PX = (16.50 / 2.0) * SCALE

# =============================================================================
# LEFT PANEL: RED SIDE (X: 0..48", Y: 72..144")
# =============================================================================
RED_OFF_X = 90
RED_OFF_Y = 120

def red_px(x_in, y_in):
    px = RED_OFF_X + (x_in - 0.0) * SCALE
    py = RED_OFF_Y + (144.0 - y_in) * SCALE
    return px, py

# Draw Red Tiles
tiles_red = [
    (0, 120, 24, 144, "TILE 31 (Corner)\n(0..24\", 120..144\")", "#1b1f2b"),
    (24, 120, 48, 144, "TILE 32\n(24..48\", 120..144\")", "#161922"),
    (0, 96, 24, 120, "TILE 25\n(0..24\", 96..120\")", "#161922"),
    (24, 96, 48, 120, "TILE 26\n(24..48\", 96..120\")", "#1b1f2b"),
    (0, 72, 24, 96, "TILE 19\n(0..24\", 72..96\")", "#1b1f2b"),
    (24, 72, 48, 96, "TILE 20\n(24..48\", 72..96\")", "#161922"),
]

for x_min, y_min, x_max, y_max, label, col in tiles_red:
    px1, py1 = red_px(x_min, y_max)
    px2, py2 = red_px(x_max, y_min)
    draw.rectangle([px1, py1, px2, py2], fill=col, outline="#334155", width=2)
    draw.text((px1 + 15, py1 + 15), label, fill="#64748b")

# Tile 25 Top Half highlight (Y: 108..120")
t25_th_p1 = red_px(0.0, 120.0)
t25_th_p2 = red_px(24.0, 108.0)
draw.rectangle([t25_th_p1[0], t25_th_p1[1], t25_th_p2[0], t25_th_p2[1]], fill="#2d151c", outline="#e11d48", width=2)
draw.text((t25_th_p1[0] + 15, t25_th_p2[1] - 22), "Tile 25 Top Half (Y: 108..120\")", fill="#f43f5e")

# Wall lines
top_wall_p1 = red_px(0.0, 144.0)
top_wall_p2 = red_px(48.0, 144.0)
draw.line([top_wall_p1, top_wall_p2], fill="#cbd5e1", width=5)
draw.text((top_wall_p1[0] + 10, top_wall_p1[1] + 8), "Top Perimeter Wall (Y = 144\")", fill="#cbd5e1")

left_wall_p1 = red_px(0.0, 144.0)
left_wall_p2 = red_px(0.0, 72.0)
draw.line([left_wall_p1, left_wall_p2], fill="#cbd5e1", width=5)
draw.text((left_wall_p1[0] + 10, left_wall_p2[1] - 25), "Left Wall (X = 0\")", fill="#cbd5e1")

# Single-inch ticks for Red (X: 0..48, Y: 72..144)
for x in range(0, 49, 2):
    px, _ = red_px(x, 72.0)
    is_major = (x % 12 == 0)
    tick_len = 10 if is_major else 5
    tick_col = "#38bdf8" if x == 12 else ("#ffffff" if is_major else "#475569")
    draw.line([px, red_px(0, 72)[1], px, red_px(0, 72)[1] + tick_len], fill=tick_col, width=2 if is_major else 1)
    if is_major or x == 12:
        draw.text((px - 8, red_px(0, 72)[1] + tick_len + 3), str(x), fill=tick_col)

for y in range(72, 145, 2):
    _, py = red_px(0.0, y)
    is_major = (y % 12 == 0)
    tick_len = 10 if is_major else 5
    tick_col = "#38bdf8" if y == 126 else ("#ffffff" if is_major else "#475569")
    draw.line([red_px(0, 0)[0] - tick_len, py, red_px(0, 0)[0], py], fill=tick_col, width=2 if is_major else 1)
    if is_major or y == 126:
        draw.text((red_px(0, 0)[0] - tick_len - 28, py - 6), str(y), fill=tick_col)

# Robot at X = 12.0", Y = 126.0", Heading = 270°
# Y span: 126 - 8.25 = 117.75" to 126 + 8.25 = 134.25"
# X span: 12 - 8.875 = 3.125" to 12 + 8.875 = 20.875"
r_cx, r_cy = red_px(12.0, 126.0)
draw.rectangle([r_cx - HALF_W_PX, r_cy - HALF_L_PX, r_cx + HALF_W_PX, r_cy + HALF_L_PX], fill="#4a151b", outline="#f43f5e", width=3)
draw.ellipse([r_cx - 6, r_cy - 6, r_cx + 6, r_cy + 6], fill="#38bdf8")
draw.text((r_cx - 60, r_cy - 8), "Robot Center\n(X=12\", Y=126\")", fill="#ffffff")

# Clearances & Overlap Callouts
top_edge_y = red_px(12.0, 126.0 + 8.25)[1]
bot_edge_y = red_px(12.0, 126.0 - 8.25)[1]
seam_120_y = red_px(12.0, 120.0)[1]

draw.line([r_cx + HALF_W_PX + 15, top_edge_y, r_cx + HALF_W_PX + 15, seam_120_y], fill="#38bdf8", width=2)
draw.text((r_cx + HALF_W_PX + 22, (top_edge_y + seam_120_y)/2 - 8), "6.25\" in Tile 31", fill="#38bdf8")

draw.line([r_cx + HALF_W_PX + 15, seam_120_y, r_cx + HALF_W_PX + 15, bot_edge_y], fill="#4ade80", width=2)
draw.text((r_cx + HALF_W_PX + 22, (seam_120_y + bot_edge_y)/2 - 8), "2.25\" in Tile 25 Top Half", fill="#4ade80")

wall_dist_top = red_px(12.0, 144.0)[1]
draw.line([r_cx, wall_dist_top, r_cx, top_edge_y], fill="#fbbf24", width=2)
draw.text((r_cx - 50, (wall_dist_top + top_edge_y)/2 - 8), "9.75\" to Top Wall", fill="#fbbf24")

draw.text((RED_OFF_X, 35), "RED ALLIANCE PARK AT Y = 126.0\" (TILES 19, 25, 31)", fill="#ffffff")
draw.text((RED_OFF_X, 60), "Center: (X=12.0\", Y=126.0\") | Touching Tile 25 Top Half (117.75\" to 120.0\")", fill="#f43f5e")


# =============================================================================
# RIGHT PANEL: BLUE SIDE (X: 96..144", Y: 0..72")
# Opposite Flipped Y concept: Robot Center at X = 132.0", Y = 18.0" (Heading = 90°)
# Y span: 18 - 8.25 = 9.75" to 18 + 8.25 = 26.25"
# X span: 132 - 8.875 = 123.125" to 132 + 8.875 = 140.875"
# =============================================================================
BLUE_OFF_X = 990
BLUE_OFF_Y = 120

def blue_px(x_in, y_in):
    px = BLUE_OFF_X + (x_in - 96.0) * SCALE
    py = BLUE_OFF_Y + (72.0 - y_in) * SCALE
    return px, py

# Draw Blue Tiles
tiles_blue = [
    (120, 48, 144, 72, "TILE 18\n(120..144\", 48..72\")", "#161922"),
    (96, 48, 120, 72, "TILE 17\n(96..120\", 48..72\")", "#1b1f2b"),
    (120, 24, 144, 48, "TILE 12\n(120..144\", 24..48\")", "#1b1f2b"),
    (96, 24, 120, 48, "TILE 11\n(96..120\", 24..48\")", "#161922"),
    (120, 0, 144, 24, "TILE 6 (Corner)\n(120..144\", 0..24\")", "#161922"),
    (96, 0, 120, 24, "TILE 5\n(96..120\", 0..24\")", "#1b1f2b"),
]

for x_min, y_min, x_max, y_max, label, col in tiles_blue:
    px1, py1 = blue_px(x_min, y_max)
    px2, py2 = blue_px(x_max, y_min)
    draw.rectangle([px1, py1, px2, py2], fill=col, outline="#334155", width=2)
    draw.text((px1 + 15, py1 + 15), label, fill="#64748b")

# Tile 12 Bottom Half highlight (Y: 24..36")
t12_bh_p1 = blue_px(120.0, 36.0)
t12_bh_p2 = blue_px(144.0, 24.0)
draw.rectangle([t12_bh_p1[0], t12_bh_p1[1], t12_bh_p2[0], t12_bh_p2[1]], fill="#142644", outline="#2563eb", width=2)
draw.text((t12_bh_p1[0] + 15, t12_bh_p1[1] + 18), "Tile 12 Bottom Half (Y: 24..36\")", fill="#60a5fa")

# Wall lines
bot_wall_p1 = blue_px(96.0, 0.0)
bot_wall_p2 = blue_px(144.0, 0.0)
draw.line([bot_wall_p1, bot_wall_p2], fill="#cbd5e1", width=5)
draw.text((bot_wall_p1[0] + 10, bot_wall_p1[1] - 20), "Bottom Perimeter Wall (Y = 0\")", fill="#cbd5e1")

right_wall_p1 = blue_px(144.0, 72.0)
right_wall_p2 = blue_px(144.0, 0.0)
draw.line([right_wall_p1, right_wall_p2], fill="#cbd5e1", width=5)
draw.text((right_wall_p1[0] - 170, right_wall_p1[1] + 10), "Right Wall (X = 144\")", fill="#cbd5e1")

# Single-inch ticks for Blue (X: 96..144, Y: 0..72)
for x in range(96, 145, 2):
    px, _ = blue_px(x, 0.0)
    is_major = (x % 12 == 0)
    tick_len = 10 if is_major else 5
    tick_col = "#38bdf8" if x == 132 else ("#ffffff" if is_major else "#475569")
    draw.line([px, blue_px(0, 0)[1], px, blue_px(0, 0)[1] + tick_len], fill=tick_col, width=2 if is_major else 1)
    if is_major or x == 132:
        draw.text((px - 14, blue_px(0, 0)[1] + tick_len + 3), str(x), fill=tick_col)

for y in range(0, 73, 2):
    _, py = blue_px(96.0, y)
    is_major = (y % 12 == 0)
    tick_len = 10 if is_major else 5
    tick_col = "#38bdf8" if y == 18 else ("#ffffff" if is_major else "#475569")
    draw.line([blue_px(96, 0)[0] - tick_len, py, blue_px(96, 0)[0], py], fill=tick_col, width=2 if is_major else 1)
    if is_major or y == 18:
        draw.text((blue_px(96, 0)[0] - tick_len - 28, py - 6), str(y), fill=tick_col)

# Robot at X = 132.0", Y = 18.0", Heading = 90°
# Y span: 18 - 8.25 = 9.75" to 18 + 8.25 = 26.25"
# X span: 132 - 8.875 = 123.125" to 132 + 8.875 = 140.875"
b_cx, b_cy = blue_px(132.0, 18.0)
draw.rectangle([b_cx - HALF_W_PX, b_cy - HALF_L_PX, b_cx + HALF_W_PX, b_cy + HALF_L_PX], fill="#1e3a5f", outline="#38bdf8", width=3)
draw.ellipse([b_cx - 6, b_cy - 6, b_cx + 6, b_cy + 6], fill="#ef4444")
draw.text((b_cx - 60, b_cy - 8), "Robot Center\n(X=132\", Y=18\")", fill="#ffffff")

# Clearances & Overlap Callouts
b_top_edge_y = blue_px(132.0, 18.0 + 8.25)[1]
b_bot_edge_y = blue_px(132.0, 18.0 - 8.25)[1]
b_seam_24_y = blue_px(132.0, 24.0)[1]

draw.line([b_cx - HALF_W_PX - 15, b_top_edge_y, b_cx - HALF_W_PX - 15, b_seam_24_y], fill="#4ade80", width=2)
draw.text((b_cx - HALF_W_PX - 175, (b_top_edge_y + b_seam_24_y)/2 - 8), "2.25\" in Tile 12 Bottom Half", fill="#4ade80")

draw.line([b_cx - HALF_W_PX - 15, b_seam_24_y, b_cx - HALF_W_PX - 15, b_bot_edge_y], fill="#38bdf8", width=2)
draw.text((b_cx - HALF_W_PX - 120, (b_seam_24_y + b_bot_edge_y)/2 - 8), "6.25\" in Tile 6", fill="#38bdf8")

wall_dist_bot = blue_px(132.0, 0.0)[1]
draw.line([b_cx, b_bot_edge_y, b_cx, wall_dist_bot], fill="#fbbf24", width=2)
draw.text((b_cx - 60, (b_bot_edge_y + wall_dist_bot)/2 - 8), "9.75\" to Bottom Wall", fill="#fbbf24")

draw.text((BLUE_OFF_X, 35), "BLUE ALLIANCE PARK AT Y = 18.0\" (TILES 5, 6, 11, 12, 17, 18)", fill="#ffffff")
draw.text((BLUE_OFF_X, 60), "Center: (X=132.0\", Y=18.0\") | Touching Tile 12 Bottom Half (24.0\" to 26.25\")", fill="#60a5fa")

output_path = "C:/Users/smcev/StudioProjects/Quickstart/preview_multi_tile_126_18.png"
im.save(output_path)
print(f"Multi-tile preview saved to: {output_path}")
