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

def get_vel(base_vel_at_24, dist):
    slope = 200.0 / 24.0
    return min(2400.0, max(1000.0, base_vel_at_24 + (dist - 24.0) * slope))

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
        label += " (Start)"
    elif d == 48:
        label += " (+24\")"
    draw.text((x - 18, HEIGHT - PAD_B + 12), label, fill="#9ca3af")
    draw.line([x, HEIGHT - PAD_B, x, HEIGHT - PAD_B + 6], fill="#6b7280", width=2)

# Draw Title and Subtitles
draw.text((PAD_L, 25), "Launcher Target Velocity vs. AprilTag Distance (Linear Curve)", fill="#ffffff")
draw.text((PAD_L, 48), "Formula: Base (24\") + (Distance - 24\") * (200 ticks / 24 inches)", fill="#9ca3af")

# Axis Labels
draw.text((WIDTH // 2 - 70, HEIGHT - 35), "Distance from AprilTag (Inches)", fill="#e5e7eb")
draw.text((15, PAD_T - 30), "Velocity (Ticks/sec)", fill="#e5e7eb")

# Plot Lines (step of 0.5 inches)
d_vals = [MIN_DIST + i * 0.5 for i in range(int((MAX_DIST - MIN_DIST) / 0.5) + 1)]

# Nectar (Blue) Line: Base 1280 @ 24", 1480 @ 48"
nectar_pts = [to_screen(d, get_vel(1280.0, d)) for d in d_vals]
for i in range(len(nectar_pts) - 1):
    draw.line([nectar_pts[i], nectar_pts[i + 1]], fill="#38bdf8", width=3)

# Pollen (Yellow) Line: Base 1250 @ 24", 1450 @ 48"
pollen_pts = [to_screen(d, get_vel(1250.0, d)) for d in d_vals]
for i in range(len(pollen_pts) - 1):
    draw.line([pollen_pts[i], pollen_pts[i + 1]], fill="#facc15", width=3)

# Plot Points & Value Callouts at Key Distances
for d in [24.0, 36.0, 48.0, 60.0, 72.0, 84.0]:
    v_nec = get_vel(1280.0, d)
    v_pol = get_vel(1250.0, d)

    nx, ny = to_screen(d, v_nec)
    px, py = to_screen(d, v_pol)

    # Nectar marker (Blue)
    r = 5
    draw.ellipse([nx - r, ny - r, nx + r, ny + r], fill="#0284c7", outline="#ffffff", width=2)
    # Pollen marker (Yellow)
    draw.ellipse([px - r, py - r, px + r, py + r], fill="#ca8a04", outline="#ffffff", width=2)

    # Callouts
    draw.text((nx - 15, ny - 20), f"{int(v_nec)}", fill="#38bdf8")
    draw.text((px - 15, py + 8), f"{int(v_pol)}", fill="#facc15")

# Draw Legend
leg_x = WIDTH - PAD_R - 280
leg_y = PAD_T + 15
draw.rectangle([leg_x - 10, leg_y - 10, leg_x + 270, leg_y + 65], fill="#111827", outline="#374151", width=1)

# Nectar Legend Item (Blue)
draw.line([leg_x, leg_y + 10, leg_x + 35, leg_y + 10], fill="#38bdf8", width=3)
draw.ellipse([leg_x + 14, leg_y + 6, leg_x + 22, leg_y + 14], fill="#0284c7", outline="#ffffff", width=1)
draw.text((leg_x + 45, leg_y + 2), "Nectar (Blue): 1280 @ 24\", 1480 @ 48\"", fill="#e5e7eb")

# Pollen Legend Item (Yellow)
draw.line([leg_x, leg_y + 40, leg_x + 35, leg_y + 40], fill="#facc15", width=3)
draw.ellipse([leg_x + 14, leg_y + 36, leg_x + 22, leg_y + 44], fill="#ca8a04", outline="#ffffff", width=1)
draw.text((leg_x + 45, leg_y + 32), "Pollen (Yellow): 1250 @ 24\", 1450 @ 48\"", fill="#e5e7eb")

output_path = os.path.join("C:/Users/smcev/StudioProjects/Quickstart", "launcher_speed_by_distance.png")
im.save(output_path)
print(f"Plot saved to: {output_path}")
