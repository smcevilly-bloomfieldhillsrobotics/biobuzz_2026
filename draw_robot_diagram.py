import math
from PIL import Image, ImageDraw

WIDTH = 1000
HEIGHT = 1000

# Robot Actual Dimensions:
# Width = 17.75" (Lateral X: -8.875" to +8.875")
# Length = 16.50" (Longitudinal Y: -8.25" to +8.25")
ROBOT_W_IN = 17.75
ROBOT_L_IN = 16.50
HALF_W_IN = ROBOT_W_IN / 2.0  # 8.875"
HALF_L_IN = ROBOT_L_IN / 2.0  # 8.250"

# Scale: 40 pixels per inch
SCALE = 40.0
CENTER_X = WIDTH / 2.0
CENTER_Y = HEIGHT / 2.0

def r_to_px(rx, ry):
    # rx: inches right(+) / left(-)
    # ry: inches forward(+) / backward(-)
    px = CENTER_X + rx * SCALE
    py = CENTER_Y - ry * SCALE
    return px, py

im = Image.new("RGB", (WIDTH, HEIGHT), "#12151c")
draw = ImageDraw.Draw(im)

# Grid background (every 2 inches)
for i in range(-12, 13, 2):
    gx, _ = r_to_px(i, 0)
    draw.line([gx, 60, gx, HEIGHT - 60], fill="#1c202a", width=1)
    _, gy = r_to_px(0, i)
    draw.line([60, gy, WIDTH - 60, gy], fill="#1c202a", width=1)

# Center Origin Axes
draw.line([CENTER_X, 80, CENTER_X, HEIGHT - 80], fill="#2f384d", width=2)
draw.line([80, CENTER_Y, WIDTH - 80, CENTER_Y], fill="#2f384d", width=2)

# =============================================================================
# Robot Chassis (17.75" Wide x 16.5" Long)
# =============================================================================
x1, y1 = r_to_px(-HALF_W_IN, HALF_L_IN)
x2, y2 = r_to_px(HALF_W_IN, -HALF_L_IN)
draw.rectangle([x1, y1, x2, y2], fill="#181c24", outline="#4a5568", width=4)

# 4 Mecanum Wheels (4" dia x 2" wide)
wheel_w = 1.8 * SCALE
wheel_h = 3.8 * SCALE

def draw_mecanum(draw, center_rx, center_ry, name, roller_slant):
    wx, wy = r_to_px(center_rx, center_ry)
    draw.rectangle([wx - wheel_w/2, wy - wheel_h/2, wx + wheel_w/2, wy + wheel_h/2], fill="#2d3748", outline="#cbd5e1", width=2)
    for r in range(-3, 4):
        offset = r * 15
        if roller_slant == "pos":
            draw.line([wx - wheel_w/2 + 2, wy + offset - 8, wx + wheel_w/2 - 2, wy + offset + 8], fill="#718096", width=2)
        else:
            draw.line([wx - wheel_w/2 + 2, wy + offset + 8, wx + wheel_w/2 - 2, wy + offset - 8], fill="#718096", width=2)
    draw.text((wx - 15, wy - 6), name, fill="#cbd5e1")

# Wheel centers: Track width 15.0" (rx = +/- 7.5"), Wheel base 13.5" (ry = +/- 6.75")
draw_mecanum(draw, -7.5, 6.0, "FL", "pos")
draw_mecanum(draw, 7.5, 6.0, "FR", "neg")
draw_mecanum(draw, -7.5, -6.0, "BL", "neg")
draw_mecanum(draw, 7.5, -6.0, "BR", "pos")

# =============================================================================
# Limelight 3A Vision Camera (Front Center, +Y = 7.8")
# =============================================================================
ll_x1, ll_y1 = r_to_px(-2.2, 8.0)
ll_x2, ll_y2 = r_to_px(2.2, 5.8)
draw.rectangle([ll_x1, ll_y1, ll_x2, ll_y2], fill="#0284c7", outline="#38bdf8", width=2)
draw.text((ll_x1 + 8, ll_y1 + 8), "Limelight 3A\nCamera (Z=16\")", fill="#ffffff")

# Front arrow & Forward indicator
draw.polygon([
    r_to_px(0, 10.4),
    r_to_px(-1.2, 9.0),
    r_to_px(1.2, 9.0)
], fill="#22c55e")
draw.text((CENTER_X - 35, y1 - 45), "FRONT (FORWARD)", fill="#22c55e")

# =============================================================================
# Intake & Dual Launchers
# =============================================================================
nl_x, nl_y = r_to_px(3.4, 2.5)
draw.ellipse([nl_x - 28, nl_y - 28, nl_x + 28, nl_y + 28], fill="#f59e0b", outline="#fbbf24", width=3)
draw.text((nl_x - 22, nl_y - 6), "Nectar", fill="#ffffff")

pl_x, pl_y = r_to_px(-3.4, 2.5)
draw.ellipse([pl_x - 28, pl_y - 28, pl_x + 28, pl_y + 28], fill="#a855f7", outline="#c084fc", width=3)
draw.text((pl_x - 20, pl_y - 6), "Pollen", fill="#ffffff")

in_x1, in_y1 = r_to_px(-4.2, 0.4)
in_x2, in_y2 = r_to_px(4.2, -1.8)
draw.rectangle([in_x1, in_y1, in_x2, in_y2], fill="#334155", outline="#64748b", width=2)
draw.text((in_x1 + 55, in_y1 + 25), "Intake Hopper", fill="#94a3b8")

# Center of Robot Origin Marker (0,0)
draw.ellipse([CENTER_X - 6, CENTER_Y - 6, CENTER_X + 6, CENTER_Y + 6], fill="#ffffff", outline="#ef4444", width=2)
draw.text((CENTER_X + 12, CENTER_Y - 14), "(0, 0) Center of Rotation", fill="#ffffff")

# =============================================================================
# goBILDA Pinpoint Odometry Computer (Mounted Centered X=0, at Rear Y=-7.0")
# =============================================================================
pp_w = 4.0 * SCALE
pp_h = 2.0 * SCALE
pp_cx, pp_cy = r_to_px(0.0, -7.0)
draw.rectangle([pp_cx - pp_w/2, pp_cy - pp_h/2, pp_cx + pp_w/2, pp_cy + pp_h/2], fill="#1e293b", outline="#ec4899", width=3)

# Indicator LEDs
draw.ellipse([pp_cx - 55, pp_cy - 18, pp_cx - 45, pp_cy - 8], fill="#22c55e")
draw.ellipse([pp_cx - 35, pp_cy - 18, pp_cx - 25, pp_cy - 8], fill="#3b82f6")
draw.text((pp_cx - 60, pp_cy - 3), "goBILDA Pinpoint Computer", fill="#f43f5e")
draw.text((pp_cx - 55, pp_cy + 13), "Mounted: X=0\" (Center), Rear", fill="#ffffff")

# =============================================================================
# Pinpoint Odometry Pods (Tracking Wheels)
# X Pod Offset = 8.0" (Lateral: Left of center)
# Y Pod Offset = -1.5" (Longitudinal: 1.5" Back from center)
# =============================================================================
# X-POD (Left flank, tracking forward/reverse):
xpod_rx, xpod_ry = -8.0, -1.5
xpod_px, xpod_py = r_to_px(xpod_rx, xpod_ry)
xpod_w, xpod_h = 0.6 * SCALE, 1.8 * SCALE
draw.rectangle([xpod_px - xpod_w/2, xpod_py - xpod_h/2, xpod_px + xpod_w/2, xpod_py + xpod_h/2], fill="#ec4899", outline="#f43f5e", width=2)
# Wire connecting X Pod to Rear Pinpoint
draw.line([xpod_px + 8, xpod_py, xpod_px + 8, pp_cy, pp_cx - pp_w/2, pp_cy], fill="#ec4899", width=2)

# Y-POD (Right flank, tracking lateral strafe):
ypod_rx, ypod_ry = 8.0, -1.5
ypod_px, ypod_py = r_to_px(ypod_rx, ypod_ry)
ypod_w, ypod_h = 1.8 * SCALE, 0.6 * SCALE
draw.rectangle([ypod_px - ypod_w/2, ypod_py - ypod_h/2, ypod_px + ypod_w/2, ypod_py + ypod_h/2], fill="#06b6d4", outline="#22d3ee", width=2)
# Wire connecting Y Pod to Rear Pinpoint
draw.line([ypod_px - 8, ypod_py, ypod_px - 8, pp_cy, pp_cx + pp_w/2, pp_cy], fill="#06b6d4", width=2)

# =============================================================================
# Dimensions and Labels
# =============================================================================
# Width line: Top (17.75")
dim_y = y1 - 25
draw.line([x1, dim_y, x2, dim_y], fill="#fbbf24", width=2)
draw.line([x1, dim_y - 8, x1, dim_y + 8], fill="#fbbf24", width=2)
draw.line([x2, dim_y - 8, x2, dim_y + 8], fill="#fbbf24", width=2)
draw.text((CENTER_X - 52, dim_y - 20), "17.75\" Actual Width", fill="#fbbf24")

# Length line: Right side (16.50")
dim_x = x2 + 35
draw.line([dim_x, y1, dim_x, y2], fill="#fbbf24", width=2)
draw.line([dim_x - 8, y1, dim_x + 8, y1], fill="#fbbf24", width=2)
draw.line([dim_x - 8, y2, dim_x + 8, y2], fill="#fbbf24", width=2)
draw.text((dim_x + 12, CENTER_Y - 8), "16.50\" Actual Length", fill="#fbbf24")

# X-Pod Offset dimensions
draw.line([CENTER_X, xpod_py, xpod_px, xpod_py], fill="#ec4899", width=2)
draw.line([CENTER_X, xpod_py - 5, CENTER_X, xpod_py + 5], fill="#ec4899", width=2)
draw.line([xpod_px, xpod_py - 5, xpod_px, xpod_py + 5], fill="#ec4899", width=2)
draw.text((xpod_px + 70, xpod_py - 18), "X-Offset: 8.0\" (203.2 mm)", fill="#ec4899")

# Longitudinal offset from center (1.5" back)
draw.line([xpod_px - 25, CENTER_Y, xpod_px - 25, xpod_py], fill="#ec4899", width=2)
draw.line([xpod_px - 30, CENTER_Y, xpod_px - 20, CENTER_Y], fill="#ec4899", width=2)
draw.line([xpod_px - 30, xpod_py, xpod_px - 20, xpod_py], fill="#ec4899", width=2)
draw.text((xpod_px - 150, (CENTER_Y + xpod_py)/2 - 8), "Y-Offset: 1.5\"", fill="#ec4899")

# Pod Description Callouts
draw.text((xpod_px - 155, xpod_py + 25), "X-ODOMETRY POD\nTracks Y-Axis (Forward/Back)\nOffset: -8.0\" X, -1.5\" Y", fill="#f43f5e")
draw.text((ypod_px - 30, ypod_py + 25), "Y-ODOMETRY POD\nTracks X-Axis (Strafe)\nOffset: +8.0\" X, -1.5\" Y", fill="#22d3ee")

# Header & Legend
draw.text((40, 25), "FTC BIOBUZZ ROBOT HARDWARE & ODOMETRY ARCHITECTURE", fill="#ffffff")
draw.text((40, 48), "Actual Dimensions: 17.75\" W x 16.50\" L | Rear Pinpoint Computer (X=0) & Symmetrical Pods", fill="#94a3b8")

output_path = "C:/Users/smcev/StudioProjects/Quickstart/robot_dimensions_diagram.png"
im.save(output_path)
print(f"Robot diagram exported to: {output_path}")
