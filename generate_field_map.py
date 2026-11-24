from PIL import Image, ImageDraw, ImageFont
import math
import os

# Create a large high-resolution 1600x1600 canvas so text has plenty of room
W, H = 1600, 1600
MARGIN = 140
FIELD_SIZE = W - 2 * MARGIN  # 1320 px
SCALE = FIELD_SIZE / 144.0

img = Image.new('RGB', (W, H), '#14151d')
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
    draw.line([(x, MARGIN), (x, H - MARGIN)], fill='#252838', width=1)
    draw.line([(MARGIN, y), (MARGIN + FIELD_SIZE, y)], fill='#252838', width=1)

# Outer Border
draw.rectangle([MARGIN, MARGIN, MARGIN + FIELD_SIZE, H - MARGIN], outline='#5a6080', width=3)

# Tile Labels (T1..T36)
for row in range(6):
    for col in range(6):
        num = row * 6 + col + 1
        tx = MARGIN + col * tile_px + 10
        ty = (H - MARGIN) - (row + 1) * tile_px + 10
        draw.text((tx, ty), f"T{num}", fill='#2e3347')

# Red Park Zone (Tile 25: X 0..24, Y 96..120)
rx1, ry1 = f2c(0.0, 120.0)
rx2, ry2 = f2c(24.0, 96.0)
draw.rectangle([rx1, ry1, rx2, ry2], fill='#381414', outline='#ef5350', width=2)
draw.text((rx1 + 12, ry1 + 12), "RED PARK (Tile 25)", fill='#ef5350')

# Blue Park Zone (Tile 12: X 120..144, Y 24..48)
bx1, by1 = f2c(120.0, 48.0)
bx2, by2 = f2c(144.0, 24.0)
draw.rectangle([bx1, by1, bx2, by2], fill='#10223d', outline='#42a5f5', width=2)
draw.text((bx1 + 12, by1 + 12), "BLUE PARK (Tile 12)", fill='#42a5f5')

# Center Hive (X: 60..84, Y: 60..84)
hx1, hy1 = f2c(60.0, 84.0)
hx2, hy2 = f2c(84.0, 60.0)
draw.rectangle([hx1, hy1, hx2, hy2], fill='#30270a', outline='#ffd600', width=2)
hcx, hcy = f2c(72.0, 72.0)
draw.text((hcx - 42, hcy - 8), "CENTER HIVE (72, 72)", fill='#ffea00')

# Coordinates Axis Labels
for d in range(0, 145, 24):
    cx, _ = f2c(d, 0)
    draw.text((cx - 10, H - MARGIN + 14), f"{d}\"", fill='#7c829e')
    draw.text((cx - 10, MARGIN - 26), f"{d}\"", fill='#7c829e')
    _, cy = f2c(0, d)
    draw.text((MARGIN - 42, cy - 6), f"{d}\"", fill='#7c829e')
    draw.text((W - MARGIN + 12, cy - 6), f"{d}\"", fill='#7c829e')

# Field orientation notes
draw.text((W // 2 - 120, H - MARGIN + 40), "Red Alliance Wall (Bottom / Audience Y=0)", fill='#ff8a80')
draw.text((W // 2 - 120, MARGIN - 50), "Top Scoring Wall (Opposite Y=144)", fill='#82b1ff')

# Distinct active poses from PedroPaths.kt with tailored label placement (dx, dy)
# dx, dy is offset in pixels from circle center
poses = [
    # Red Poses
    ("aprilTagStartPose", 63.0, 9.0, 90.0, '#ff3d00', 12, 10),
    ("altStartPose", 39.0, 9.0, 90.0, '#ff6d00', -120, 12),
    ("altIntermediateTarget", 39.0, 19.0, 65.0, '#ff9100', -165, -16),
    ("originCornerPose", 10.5, 10.5, 270.0, '#ffd700', 14, -14),
    ("parkPose1", 28.0, 9.0, 90.0, '#ff8a80', -100, -20),
    ("parkPose2", 28.0, 96.0, 90.0, '#ff8a80', 14, -10),
    ("parkEndPose", 18.0, 94.0, 90.0, '#ef5350', -140, 12),
    ("redOppositeParkEndPose", 18.0, 124.0, 270.0, '#d32f2f', 14, 12),
    ("redTopStdStartPose", 63.0, 135.0, 270.0, '#ff3d00', 14, -22),
    ("redTopAltStartPose", 39.0, 128.0, 278.0, '#ff7043', -165, -18),
    ("redOppositeShootPose", 55.0, 128.0, 270.0, '#ff1744', 14, 8),
    ("aprilTagIntermediatePose", 36.0, 120.0, 90.0, '#ff8a80', -195, 6),
    ("aprilTagFinalPose", 55.0, 125.0, 270.0, '#ff5252', 14, -22),

    # Blue Poses
    ("blueSimpleStartPose", 120.0, 9.0, 90.0, '#2979ff', -160, 12),
    ("blueOppositeParkEndPose", 126.0, 20.0, 90.0, '#00b0ff', -185, -20),
    ("blueParkEndPose", 126.0, 50.0, 270.0, '#1565c0', -140, 12),
    ("blueAprilTagFinalPose", 81.0, 9.0, 90.0, '#2979ff', 14, 12),
    ("blueOppositeShootPose", 89.0, 16.0, 90.0, '#00e5ff', 14, -18),
    ("blueAprilTagStartPose", 81.0, 135.0, 270.0, '#2979ff', 14, -22),
    ("blueTopAltStartPose", 105.0, 135.0, 270.0, '#82b1ff', -155, -22),
    ("blueAltIntermediateTarget", 105.0, 125.0, 245.0, '#80d8ff', 14, -14),
    ("blueAprilTagIntermediatePose", 81.0, 108.0, 270.0, '#82b1ff', 14, 6),
    ("blueAltIntermediatePose", 108.0, 24.0, 270.0, '#82b1ff', 14, 14),
]

# Draw each pose, heading vector, and immediate text label right next to the circle
for name, x, y, deg, color, lx_off, ly_off in poses:
    cx, cy = f2c(x, y)
    rad = math.radians(deg)

    # Heading line (direction robot faces)
    vec_len = 24
    hx = cx + vec_len * math.cos(rad)
    hy = cy - vec_len * math.sin(rad)
    draw.line([(cx, cy), (hx, hy)], fill=color, width=3)

    # Circle marker
    r = 6
    draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=color, outline='#ffffff', width=2)

    # Text positioned directly next to the circle
    tx = cx + lx_off
    ty = cy + ly_off
    label_line1 = name
    label_line2 = f"({x:.1f}\", {y:.1f}\", {deg:.0f}°)"

    # Background pill for readability against grid lines
    pad = 3
    # Approximate text width/height
    w1 = len(label_line1) * 6.5
    w2 = len(label_line2) * 6.5
    box_w = max(w1, w2) + 6
    box_h = 26
    draw.rectangle([tx - pad, ty - pad, tx + box_w, ty + box_h], fill='#1e212b', outline='#353a4f', width=1)

    draw.text((tx, ty), label_line1, fill='#ffffff')
    draw.text((tx, ty + 12), label_line2, fill=color)

# Top Title
draw.text((MARGIN, 40), "PedroPaths Field Poses & Headings Map (All text in-place next to poses)", fill='#ffffff')

out_path = 'doc/field_poses_map.png'
os.makedirs('doc', exist_ok=True)
img.save(out_path)
print("Successfully generated in-place labeled map at:", out_path)
