import math
import os
from PIL import Image, ImageDraw

WIDTH = 720
HEIGHT = 720
FIELD_SIZE = 144.0  # 144" x 144"
SCALE = WIDTH / FIELD_SIZE  # 5 px per inch

ROBOT_W = 17.75  # Lateral width
ROBOT_L = 16.50  # Longitudinal length

def field_to_canvas(x, y):
    cx = x * SCALE
    cy = (FIELD_SIZE - y) * SCALE
    return cx, cy

def get_tile_number(col, row):
    return row * 6 + col + 1

def draw_flower_shape(draw, cx_in, cy_in, color="#ff4081", outline="#f50057"):
    cx, cy = field_to_canvas(cx_in, cy_in)
    r = 5.0 * SCALE / 2.0
    for i in range(5):
        angle = math.radians(i * 72)
        px = cx + (r * 0.7) * math.cos(angle)
        py = cy + (r * 0.7) * math.sin(angle)
        pr = r * 0.55
        draw.ellipse([px - pr, py - pr, px + pr, py + pr], fill=color, outline=outline, width=1)
    cr = r * 0.4
    draw.ellipse([cx - cr, cy - cr, cx + cr, cy + cr], fill="#ffeb3b", outline="#fbc02d", width=1)

def draw_field(draw):
    for col in range(6):
        for row in range(6):
            x1, y1 = field_to_canvas(col * 24.0, (row + 1) * 24.0)
            x2, y2 = field_to_canvas((col + 1) * 24.0, row * 24.0)
            tile_color = "#2b2e38" if (col + row) % 2 == 0 else "#232630"
            draw.rectangle([x1, y1, x2, y2], fill=tile_color, outline="#3e4354", width=1)
            t_num = get_tile_number(col, row)
            draw.text((x1 + 6, y1 + 6), f"T{t_num}", fill="#545b70")

    draw.rectangle([0, 0, WIDTH - 1, HEIGHT - 1], outline="#60667a", width=3)

    # Center Hive
    hx1, hy1 = field_to_canvas(60.0, 84.0)
    hx2, hy2 = field_to_canvas(84.0, 60.0)
    draw.rectangle([hx1, hy1, hx2, hy2], fill="#47321e", outline="#e69c24", width=3)
    draw.text((hx1 + 25, hy1 + 45), "HIVE", fill="#ffca28")

    # AprilTag Clusters on Hive Faces
    # South Face (Audience): Y=58, X: 54..90
    st_x1, st_y1 = field_to_canvas(54.0, 60.0)
    st_x2, st_y2 = field_to_canvas(90.0, 58.0)
    draw.rectangle([st_x1, st_y1, st_x2, st_y2], fill="#00e676", outline="#ffffff", width=1)

    # North Face (Scoring): Y=86, X: 54..90
    nt_x1, nt_y1 = field_to_canvas(54.0, 86.0)
    nt_x2, nt_y2 = field_to_canvas(90.0, 84.0)
    draw.rectangle([nt_x1, nt_y1, nt_x2, nt_y2], fill="#00e676", outline="#ffffff", width=1)

    # Flowers
    draw_flower_shape(draw, 3.5, 47.0, color="#ff5252", outline="#b71c1c")
    draw_flower_shape(draw, 94.5, 3.5, color="#42a5f5", outline="#0d47a1")
    draw_flower_shape(draw, 140.5, 94.8, color="#42a5f5", outline="#0d47a1")
    draw_flower_shape(draw, 46.8, 140.5, color="#ff5252", outline="#b71c1c")

    # 4 Yellow Pollen Balls in Tile 1 (Bottom Left): Touching each other in a line flush against horizontal wall (Y = 1.75")
    ball_dia = 3.5  # 3.5" diameter
    ball_r_in = ball_dia / 2.0  # 1.75"
    ball_r_px = ball_r_in * SCALE

    # Placed in Tile 1 along bottom wall (Y = 1.75"), touching edge-to-edge
    t1_x_start = 2.0 + ball_r_in
    for i in range(4):
        bx = t1_x_start + i * ball_dia  # touching each other: spaced by exact diameter
        by = ball_r_in                  # resting flush against bottom wall
        cx, cy = field_to_canvas(bx, by)
        draw.ellipse([cx - ball_r_px, cy - ball_r_px, cx + ball_r_px, cy + ball_r_px], fill="#ffee58", outline="#f57f17", width=2)
    t1_cx, t1_cy = field_to_canvas(t1_x_start, 5.5)
    draw.text((t1_cx, t1_cy), "Pollen (4)", fill="#ffd54f")

    # 4 Yellow Pollen Balls in Tile 36 (Top Right): Touching each other in a line flush against top wall (Y = 144 - 1.75")
    t36_x_start = 142.0 - (4 * ball_dia) + ball_r_in
    for i in range(4):
        bx = t36_x_start + i * ball_dia # touching each other: spaced by exact diameter
        by = FIELD_SIZE - ball_r_in     # resting flush against top wall
        cx, cy = field_to_canvas(bx, by)
        draw.ellipse([cx - ball_r_px, cy - ball_r_px, cx + ball_r_px, cy + ball_r_px], fill="#ffee58", outline="#f57f17", width=2)
    t36_cx, t36_cy = field_to_canvas(t36_x_start - 2.0, 137.5)
    draw.text((t36_cx, t36_cy), "Pollen (4)", fill="#ffd54f")

    draw.text((10, HEIGHT - 20), "Red Alliance Wall (Bottom / Audience: 270° South)", fill="#aaaaaa")
    draw.text((10, 8), "Top Scoring Wall (90° North)", fill="#aaaaaa")

def draw_robot_with_aim(draw, x, y, heading_deg, target_x, target_y, is_locked=True):
    cx, cy = field_to_canvas(x, y)
    tx_c, ty_c = field_to_canvas(target_x, target_y)

    # Draw Aiming Line / Laser from robot center to Hive target
    beam_color = "#00e676" if is_locked else "#ff9100"
    draw.line([cx, cy, tx_c, ty_c], fill=beam_color, width=2)

    # Draw Sight Cone
    rad = math.radians(heading_deg)
    cone_len = 30.0 * SCALE
    cone_left = rad + math.radians(15.0)
    cone_right = rad - math.radians(15.0)
    draw.line([cx, cy, cx + cone_len * math.cos(cone_left), cy - cone_len * math.sin(cone_left)], fill="#37474f", width=1)
    draw.line([cx, cy, cx + cone_len * math.cos(cone_right), cy - cone_len * math.sin(cone_right)], fill="#37474f", width=1)

    # Draw Robot Chassis
    hw = (ROBOT_W / 2.0) * SCALE
    hl = (ROBOT_L / 2.0) * SCALE
    cos_h = math.cos(rad)
    sin_h = math.sin(rad)

    corners = [(+hw, +hl), (+hw, -hl), (-hw, -hl), (-hw, +hl)]
    poly = []
    for lx, ly in corners:
        px = cx + (lx * cos_h - ly * sin_h)
        py = cy - (lx * sin_h + ly * cos_h)
        poly.append((px, py))
    draw.polygon(poly, fill="#e53935", outline="#ffffff", width=2)

    # Draw Front Heading Arrow
    front_tip_x = cx + (hl + 12) * cos_h
    front_tip_y = cy - (hl + 12) * sin_h
    draw.line([cx, cy, front_tip_x, front_tip_y], fill="#ffff00", width=3)

    # Target crosshair at Hive
    r = 6
    draw.ellipse([tx_c - r, ty_c - r, tx_c + r, ty_c + r], outline="#00e676", width=2)

def generate_orbit_demo():
    # Orbit the center hive at radius R ~ 40 inches while constantly aiming at Hive (72, 72)
    frames = []
    center_x = 72.0
    center_y = 72.0
    radius = 42.0

    # Total 72 steps around the circle (5 degrees per frame)
    total_steps = 72
    breadcrumb_pts = []

    for step in range(total_steps):
        # Angle of robot around hive (in standard math coordinates)
        theta_orbit = math.radians(step * (360.0 / total_steps) - 90.0)
        rx = center_x + radius * math.cos(theta_orbit)
        ry = center_y + radius * math.sin(theta_orbit)

        # Vector from robot to hive center
        dx = center_x - rx
        dy = center_y - ry
        # Optimal heading in FTC coordinates (0° is +X/East, 90° is +Y/North)
        optimal_heading_deg = math.degrees(math.atan2(dy, dx))
        if optimal_heading_deg < 0:
            optimal_heading_deg += 360.0

        # Translation vector (tangent to circle = left stick driving)
        tangent_angle = theta_orbit + math.pi / 2.0
        stick_vx = math.cos(tangent_angle)
        stick_vy = math.sin(tangent_angle)

        dist = math.hypot(dx, dy)

        im = Image.new("RGB", (WIDTH, HEIGHT), "#1e2029")
        draw = ImageDraw.Draw(im)
        draw_field(draw)

        breadcrumb_pts.append((rx, ry))
        for px, py in breadcrumb_pts:
            cx, cy = field_to_canvas(px, py)
            draw.point([cx, cy], fill="#ff7043")

        draw_robot_with_aim(draw, rx, ry, optimal_heading_deg, center_x, center_y, is_locked=True)

        # Overlay text
        draw.text((15, 20), "TELEOP OPTION A: AUTO-AIM ASSIST WHILE DRIVING", fill="#ffffff")
        draw.text((15, 38), "Driver Translates Freely (Left Stick) | Robot Auto-Locks Heading onto AprilTag", fill="#00e676")
        draw.text((15, HEIGHT - 70), f"Robot Position: X={rx:.1f}\", Y={ry:.1f}\" | Distance to Hive: {dist:.1f}\"", fill="#81d4fa")
        draw.text((15, HEIGHT - 52), f"Auto-Aim Heading: {optimal_heading_deg:.1f}° (Camera tx = 0.0° LOCKED)", fill="#ffee58")
        draw.text((15, HEIGHT - 34), f"Left Stick: Forward={stick_vy:+.2f}, Strafe={stick_vx:+.2f} | Hold LT / LB: ACTIVE", fill="#b0bec5")

        frames.append(im)

    return frames

def generate_strafe_pass_demo():
    # Pass 2: Side-to-side strafe in front of the South Audience Cluster
    frames = []
    y_line = 24.0
    x_start = 24.0
    x_end = 120.0
    steps = 45
    breadcrumb_pts = []

    # Target is South Hive face center (72.0, 52.5)
    target_x = 72.0
    target_y = 52.5

    for step in range(steps):
        t = step / float(steps - 1)
        rx = x_start + (x_end - x_start) * t
        ry = y_line

        dx = target_x - rx
        dy = target_y - ry
        optimal_heading_deg = math.degrees(math.atan2(dy, dx))
        if optimal_heading_deg < 0:
            optimal_heading_deg += 360.0

        dist = math.hypot(dx, dy)

        im = Image.new("RGB", (WIDTH, HEIGHT), "#1e2029")
        draw = ImageDraw.Draw(im)
        draw_field(draw)

        breadcrumb_pts.append((rx, ry))
        for px, py in breadcrumb_pts:
            cx, cy = field_to_canvas(px, py)
            draw.point([cx, cy], fill="#ff7043")

        draw_robot_with_aim(draw, rx, ry, optimal_heading_deg, target_x, target_y, is_locked=True)

        draw.text((15, 20), "TELEOP OPTION A: LATERAL STRAFE AUTO-AIM DEMO", fill="#ffffff")
        draw.text((15, 38), "Robot Strafes Left-to-Right Across Field while Keeping Launcher Centered", fill="#00e676")
        draw.text((15, HEIGHT - 70), f"Robot Position: X={rx:.1f}\", Y={ry:.1f}\" | Distance to Target: {dist:.1f}\"", fill="#81d4fa")
        draw.text((15, HEIGHT - 52), f"Auto-Aim Heading: {optimal_heading_deg:.1f}° (Continuously Compensating Rotation)", fill="#ffee58")
        draw.text((15, HEIGHT - 34), "Left Stick: Full Right Strafe (+1.0) | Hold LT / LB: ACTIVE", fill="#b0bec5")

        frames.append(im)

    return frames

def main():
    base_dir = "C:/Users/smcev/StudioProjects/Quickstart"

    # 1. Orbit demo
    orbit_frames = generate_orbit_demo()
    orbit_path = os.path.join(base_dir, "teleop_auto_aim_orbit.gif")
    orbit_frames[0].save(orbit_path, save_all=True, append_images=orbit_frames[1:], duration=60, loop=0)
    print(f"Generated: {orbit_path}")

    # 2. Strafe demo
    strafe_frames = generate_strafe_pass_demo()
    strafe_path = os.path.join(base_dir, "teleop_auto_aim_strafe.gif")
    strafe_frames[0].save(strafe_path, save_all=True, append_images=strafe_frames[1:], duration=65, loop=0)
    print(f"Generated: {strafe_path}")

if __name__ == "__main__":
    main()
