from PIL import Image, ImageDraw, ImageFont
import os

WIDTH = 1000
HEIGHT = 650

im = Image.new("RGB", (WIDTH, HEIGHT), "#13161f")
draw = ImageDraw.Draw(im)

# Margins
PAD_L = 100
PAD_R = 60
PAD_T = 90
PAD_B = 90

PLOT_W = WIDTH - PAD_L - PAD_R
PLOT_H = HEIGHT - PAD_T - PAD_B

# Distance range: 20" to 96"
MIN_DIST = 20.0
MAX_DIST = 96.0

# Velocity range: 1150 to 1950 ticks/sec
MIN_VEL = 1150.0
MAX_VEL = 1950.0

def to_screen(d, v):
    x = PAD_L + ((d - MIN_DIST) / (MAX_DIST - MIN_DIST)) * PLOT_W
    y = (HEIGHT - PAD_B) - ((v - MIN_VEL) / (MAX_VEL - MIN_VEL)) * PLOT_H
    return x, y

def get_vel(dist):
    # Single unified launcher velocity formula:
    # Base: 1350.0 @ 24", 1650.0 @ 60" (+200 ticks/sec per 24" / ~8.333 ticks/inch)
    base_vel = 1350.0
    slope = 200.0 / 24.0
    return min(2400.0, max(1000.0, base_vel + (dist - 24.0) * slope))

# Draw Background Panel
draw.rectangle([PAD_L, PAD_T, WIDTH - PAD_R, HEIGHT - PAD_B], fill="#1a1e2b", outline="#374151", width=2)

# Horizontal Gridlines & Y-Axis Ticks (Velocity: 1200 to 1900 step 50)
for v in range(1200, 1950, 50):
    _, y = to_screen(MIN_DIST, v)
    draw.line([PAD_L, y, WIDTH - PAD_R, y], fill="#262c3e", width=1)
    draw.text((PAD_L - 65, y - 7), f"{v}", fill="#9ca3af")
    draw.line([PAD_L - 6, y, PAD_L, y], fill="#6b7280", width=2)

# Vertical Gridlines & X-Axis Ticks (Distance: 24" to 96" step 12")
key_distances = [24, 36, 48, 60, 72, 84, 96]
for d in key_distances:
    x, _ = to_screen(d, MIN_VEL)
    draw.line([x, PAD_T, x, HEIGHT - PAD_B], fill="#262c3e", width=1)
    label = f"{d}\""
    if d == 24:
        label += " (Base)"
    elif d == 60:
        label += " (+36\")"
    draw.text((x - 18, HEIGHT - PAD_B + 12), label, fill="#9ca3af")
    draw.line([x, HEIGHT - PAD_B, x, HEIGHT - PAD_B + 6], fill="#6b7280", width=2)

# Draw Title and Subtitles
draw.text((PAD_L, 25), "Unified Single Launcher: Projected Target Velocity vs. AprilTag Distance", fill="#ffffff")
draw.text((PAD_L, 48), "Formula: 1350.0 ticks/sec + (Distance - 24.0\") * (200.0 / 24.0 ticks/inch) | PIDF: P=80, I=0, D=0, F=12.5", fill="#38bdf8")

# Axis Labels
draw.text((WIDTH // 2 - 70, HEIGHT - 35), "Distance from AprilTag (Inches)", fill="#e5e7eb")
draw.text((15, PAD_T - 30), "Velocity (Ticks/sec)", fill="#e5e7eb")

# Plot Lines (step of 0.5 inches)
d_vals = [MIN_DIST + i * 0.5 for i in range(int((MAX_DIST - MIN_DIST) / 0.5) + 1)]

# Velocity Line (Cyan / Electric Blue)
vel_pts = [to_screen(d, get_vel(d)) for d in d_vals]
for i in range(len(vel_pts) - 1):
    draw.line([vel_pts[i], vel_pts[i + 1]], fill="#06b6d4", width=4)

# Tolerance Band (+/- 15 ticks/sec)
upper_pts = [to_screen(d, get_vel(d) + 15.0) for d in d_vals]
lower_pts = [to_screen(d, get_vel(d) - 15.0) for d in d_vals]
for i in range(len(upper_pts) - 1):
    draw.line([upper_pts[i], upper_pts[i + 1]], fill="#164e63", width=1)
    draw.line([lower_pts[i], lower_pts[i + 1]], fill="#164e63", width=1)

# Plot Points & Value Callouts at Key Distances
for d in [24.0, 36.0, 48.0, 60.0, 72.0, 84.0, 96.0]:
    v = get_vel(d)
    x, y = to_screen(d, v)

    # Point marker
    r = 6
    draw.ellipse([x - r, y - r, x + r, y + r], fill="#06b6d4", outline="#ffffff", width=2)

    # Callouts
    draw.text((x - 18, y - 24), f"{int(v)}", fill="#22d3ee")

# Draw Legend
leg_x = WIDTH - PAD_R - 320
leg_y = PAD_T + 15
draw.rectangle([leg_x - 10, leg_y - 10, leg_x + 310, leg_y + 60], fill="#111827", outline="#374151", width=1)

draw.line([leg_x, leg_y + 12, leg_x + 35, leg_y + 12], fill="#06b6d4", width=4)
draw.ellipse([leg_x + 14, leg_y + 8, leg_x + 22, leg_y + 16], fill="#06b6d4", outline="#ffffff", width=1)
draw.text((leg_x + 45, leg_y + 5), "Target Velocity (Ticks/sec)", fill="#e5e7eb")

draw.text((leg_x + 45, leg_y + 28), "Min Tolerance Gate: -15 ticks/sec", fill="#94a3b8")

output_path = os.path.join("C:/Users/smcev/StudioProjects/Quickstart", "launcher_speed_by_distance.png")
im.save(output_path)
print(f"Plot saved to: {output_path}")
