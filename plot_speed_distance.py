from PIL import Image, ImageDraw
import os

WIDTH = 1000
HEIGHT = 650

im = Image.new("RGB", (WIDTH, HEIGHT), "#13161f")
draw = ImageDraw.Draw(im)

# Margins
PAD_L = 100
PAD_R = 60
PAD_T = 108
PAD_B = 90

PLOT_W = WIDTH - PAD_L - PAD_R
PLOT_H = HEIGHT - PAD_T - PAD_B

# Horizontal floor distance range: 20" to 104"
MIN_DIST = 20.0
MAX_DIST = 104.0

# Velocity range: 1250 to 1650 ticks/sec
MIN_VEL = 1250.0
MAX_VEL = 1650.0

# Current IntakeLauncherSubsystem / LauncherConfig constants (Bistable TIPPED_UP Hive)
# Left motor = Pollen (POLLEN_TARGET_VELOCITY), Right motor = Nectar (NECTAR_TARGET_VELOCITY)
TARGET_VELOCITY = 1462.26
NECTAR_TARGET_VELOCITY = 1462.26
POLLEN_TARGET_VELOCITY = 1462.26
BASE_DISTANCE_INCHES = 56.0
VELOCITY_STEP_TICKS = 22.40
DISTANCE_SCALE_STEP_INCHES = 10.0
SLOPE = VELOCITY_STEP_TICKS / DISTANCE_SCALE_STEP_INCHES  # 2.24 ticks/sec per inch

TIPPED_UP_TAG_HEIGHT_INCHES = 49.0
TIPPED_DOWN_TAG_HEIGHT_INCHES = 35.5
HIVE_STATE_SPLIT_HEIGHT_INCHES = 42.3228
TIPPED_DOWN_VELOCITY_OFFSET_TICKS = 0.0
MIN_VELOCITY_TOLERANCE_TICKS = 15.0


def to_screen(d, v):
    x = PAD_L + ((d - MIN_DIST) / (MAX_DIST - MIN_DIST)) * PLOT_W
    y = (HEIGHT - PAD_B) - ((v - MIN_VEL) / (MAX_VEL - MIN_VEL)) * PLOT_H
    return x, y


def get_vel(dist_inches, tag_height_inches=TIPPED_UP_TAG_HEIGHT_INCHES, base_vel=TARGET_VELOCITY):
    # Matches IntakeLauncherSubsystem.getDistanceScaledVelocity(...) for bistable Hive
    state_offset = (
        TIPPED_DOWN_VELOCITY_OFFSET_TICKS
        if (tag_height_inches is not None and tag_height_inches < HIVE_STATE_SPLIT_HEIGHT_INCHES)
        else 0.0
    )
    if dist_inches <= 0.0:
        return min(2400.0, max(1000.0, base_vel + state_offset))
    vel = base_vel + (dist_inches - BASE_DISTANCE_INCHES) * SLOPE + state_offset
    return min(2400.0, max(1000.0, vel))


# Draw Background Panel
draw.rectangle([PAD_L, PAD_T, WIDTH - PAD_R, HEIGHT - PAD_B], fill="#1a1e2b", outline="#374151", width=2)

# Horizontal Gridlines & Y-Axis Ticks (Velocity: 1250 to 1650 step 50)
for v in range(1250, 1700, 50):
    _, y = to_screen(MIN_DIST, v)
    draw.line([PAD_L, y, WIDTH - PAD_R, y], fill="#262c3e", width=1)
    draw.text((PAD_L - 65, y - 7), f"{v}", fill="#9ca3af")
    draw.line([PAD_L - 6, y, PAD_L, y], fill="#6b7280", width=2)

# Vertical Gridlines & X-Axis Ticks
key_distances = [24, 36, 48, 56, 72, 84, 96]
for d in key_distances:
    x, _ = to_screen(d, MIN_VEL)
    draw.line([x, PAD_T, x, HEIGHT - PAD_B], fill="#262c3e", width=1)
    label = f'{d}"'
    if d == int(BASE_DISTANCE_INCHES):
        label += " (Base)"
    draw.text((x - 22, HEIGHT - PAD_B + 12), label, fill="#9ca3af")
    draw.line([x, HEIGHT - PAD_B, x, HEIGHT - PAD_B + 6], fill="#6b7280", width=2)

# Draw Title and Subtitles
draw.text((PAD_L, 20), "BioBuzz Dual Launchers (Right=Nectar, Left=Pollen): Target Velocity vs. Horizontal Distance", fill="#ffffff")
draw.text(
    (PAD_L, 43),
    f'Formula (TIPPED_UP): Base(N={NECTAR_TARGET_VELOCITY:.0f}, P={POLLEN_TARGET_VELOCITY:.0f}) + (HorizDist - {BASE_DISTANCE_INCHES:.0f}") * ({VELOCITY_STEP_TICKS:.0f}/{DISTANCE_SCALE_STEP_INCHES:.0f} ticks/in) | PIDF: P=300, F=13.54',
    fill="#38bdf8",
)
draw.text(
    (PAD_L, 64),
    f'Bistable Hive Geometry: TIPPED_UP = {TIPPED_UP_TAG_HEIGHT_INCHES:.1f}" (Primary Scoring), TIPPED_DOWN = {TIPPED_DOWN_TAG_HEIGHT_INCHES:.1f}" | Clamp [1000, 2400]',
    fill="#94a3b8",
)

# Axis Labels
draw.text((WIDTH // 2 - 120, HEIGHT - 35), "Horizontal Floor Distance to AprilTag (Inches)", fill="#e5e7eb")
draw.text((15, PAD_T - 22), "Velocity (Ticks/sec)", fill="#e5e7eb")

# Plot Lines (step of 0.5 inches)
d_vals = [MIN_DIST + i * 0.5 for i in range(int((MAX_DIST - MIN_DIST) / 0.5) + 1)]

# Tipped-Up Hive Velocity Line (Cyan)
vel_pts = [to_screen(d, get_vel(d, TIPPED_UP_TAG_HEIGHT_INCHES)) for d in d_vals]
for i in range(len(vel_pts) - 1):
    draw.line([vel_pts[i], vel_pts[i + 1]], fill="#06b6d4", width=4)

# Tolerance Band (+/- 15 ticks/sec)
upper_pts = [to_screen(d, get_vel(d, TIPPED_UP_TAG_HEIGHT_INCHES) + MIN_VELOCITY_TOLERANCE_TICKS) for d in d_vals]
lower_pts = [to_screen(d, get_vel(d, TIPPED_UP_TAG_HEIGHT_INCHES) - MIN_VELOCITY_TOLERANCE_TICKS) for d in d_vals]
for i in range(len(upper_pts) - 1):
    draw.line([upper_pts[i], upper_pts[i + 1]], fill="#164e63", width=1)
    draw.line([lower_pts[i], lower_pts[i + 1]], fill="#164e63", width=1)

# Plot Points & Value Callouts at Key Distances
for d in [24.0, 36.0, 48.0, 56.0, 72.0, 84.0, 96.0]:
    v = get_vel(d, TIPPED_UP_TAG_HEIGHT_INCHES)
    x, y = to_screen(d, v)
    r = 6
    draw.ellipse([x - r, y - r, x + r, y + r], fill="#06b6d4", outline="#ffffff", width=2)
    draw.text((x - 18, y - 24), f"{int(round(v))}", fill="#22d3ee")

# Draw Legend
leg_x = PAD_L + 20
leg_y = PAD_T + 15
draw.rectangle([leg_x - 10, leg_y - 10, leg_x + 365, leg_y + 60], fill="#111827", outline="#374151", width=1)

draw.line([leg_x, leg_y + 12, leg_x + 35, leg_y + 12], fill="#06b6d4", width=4)
draw.ellipse([leg_x + 14, leg_y + 8, leg_x + 22, leg_y + 16], fill="#06b6d4", outline="#ffffff", width=1)
draw.text((leg_x + 45, leg_y + 5), 'TIPPED_UP Hive (H = 49.0", Primary Target)', fill="#e5e7eb")
draw.text((leg_x + 45, leg_y + 28), "Min Tolerance Gate: -15 ticks/sec", fill="#94a3b8")

output_path = os.path.join(r"C:\Users\smcev\StudioProjects\Quickstart", "launcher_speed_by_distance.png")
im.save(output_path)
print(f"Plot saved to: {output_path}")
