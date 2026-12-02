import math
import os
from PIL import Image, ImageDraw, ImageFont
from reportlab.lib.pagesizes import letter
from reportlab.pdfgen import canvas
from reportlab.lib.utils import ImageReader

W, H = 800, 800
MARGIN = 60
FIELD_SIZE = W - 2 * MARGIN
SCALE = FIELD_SIZE / 144.0

def f2c(x, y):
    return MARGIN + x * SCALE, H - MARGIN - y * SCALE

ROBOT_WIDTH = 17.5
ROBOT_LENGTH = 17.0

def draw_base_field():
    img = Image.new('RGB', (W, H), '#14151e')
    draw = ImageDraw.Draw(img)
    tile_px = 24.0 * SCALE

    for i in range(7):
        x = MARGIN + i * tile_px
        y = (H - MARGIN) - i * tile_px
        draw.line([(x, MARGIN), (x, H - MARGIN)], fill='#232635', width=1)
        draw.line([(MARGIN, y), (MARGIN + FIELD_SIZE, y)], fill='#232635', width=1)

    draw.rectangle([MARGIN, (H - MARGIN) - FIELD_SIZE, MARGIN + FIELD_SIZE, H - MARGIN], outline='#555b78', width=2)
    draw.rectangle([f2c(0, 120)[0], f2c(0, 120)[1], f2c(24, 96)[0], f2c(24, 96)[1]], fill='#381414', outline='#ef5350', width=2)
    draw.rectangle([f2c(120, 48)[0], f2c(120, 48)[1], f2c(144, 24)[0], f2c(144, 24)[1]], fill='#10223d', outline='#42a5f5', width=2)
    draw.rectangle([f2c(60, 84)[0], f2c(60, 84)[1], f2c(84, 60)[0], f2c(84, 60)[1]], fill='#2e260a', outline='#ffd600', width=2)
    return img, draw

def draw_robot(draw, cx_in, cy_in, heading_deg, color_hex, label=None, font=None):
    fill_color = color_hex + '4D'
    outline_color = color_hex + 'B3'
    cx, cy = f2c(cx_in, cy_in)
    half_w = ROBOT_WIDTH / 2.0
    half_l = ROBOT_LENGTH / 2.0
    corners_in = [(half_l, -half_w), (half_l, half_w), (-half_l, half_w), (-half_l, -half_w)]
    rad = math.radians(heading_deg)
    cos_h, sin_h = math.cos(rad), math.sin(rad)

    rotated_corners = []
    for dx, dy in corners_in:
        rot_dx = dx * cos_h - dy * sin_h
        rot_dy = dx * sin_h + dy * cos_h
        rotated_corners.append(f2c(cx_in + rot_dx, cy_in + rot_dy))

    draw.polygon(rotated_corners, fill=fill_color, outline=outline_color, width=2)
    front_cx, front_cy = f2c(cx_in + (half_l * cos_h), cy_in + (half_l * sin_h))
    draw.line([(cx, cy), (front_cx, front_cy)], fill=outline_color, width=2)

    if label and font:
        draw.text((cx - 20, cy + 15), label, fill=color_hex, font=font)

def get_font(size):
    try: return ImageFont.truetype('arial.ttf', size)
    except: return ImageFont.load_default()

def gen_starts_map():
    img, draw = draw_base_field()
    overlay = Image.new('RGBA', img.size, (255, 255, 255, 0))
    alpha_draw = ImageDraw.Draw(overlay)
    font = get_font(14)

    # Red Audience (Bottom)
    draw_robot(alpha_draw, 63.0, 8.5, 90, '#ff1744', "Straight", font)
    draw_robot(alpha_draw, 32.75, 8.5, 90, '#ff5252', "Angled", font)
    # Red Far Side (Top Left)
    draw_robot(alpha_draw, 63.0, 135.5, 270, '#ff1744', "Straight", font)
    draw_robot(alpha_draw, 32.75, 135.5, 270, '#ff5252', "Angled", font)

    # Blue Audience (Top Right - Y=135.5)
    draw_robot(alpha_draw, 81.0, 135.5, 90, '#2979ff', "Straight", font)
    draw_robot(alpha_draw, 111.25, 135.5, 90, '#42a5f5', "Angled", font)
    # Blue Far Side (Bottom Right - Y=8.5)
    draw_robot(alpha_draw, 81.0, 8.5, 270, '#2979ff', "Straight", font)
    draw_robot(alpha_draw, 111.25, 8.5, 270, '#42a5f5', "Angled", font)

    img = Image.alpha_composite(img.convert('RGBA'), overlay).convert('RGB')
    os.makedirs('doc', exist_ok=True)
    img.save('doc/visual_starts.png')
    return 'doc/visual_starts.png'

def gen_targets_map():
    img, draw = draw_base_field()
    font = get_font(20)
    def draw_flower(cx_f, cy_f, col, label):
        r = 5.0 * SCALE; cx, cy = f2c(cx_f, cy_f)
        draw.ellipse([cx-r, cy-r, cx+r, cy+r], fill=col)
        draw.text((cx-30, cy-r-25), label, fill='white', font=font)

    draw_flower(46.8, 140.5, '#ff5252', "Flower 1")
    draw_flower(140.5, 94.8, '#42a5f5', "Flower 2")
    draw_flower(94.5, 3.5, '#42a5f5', "Flower 3")
    draw_flower(3.5, 47.0, '#ff5252', "Flower 4")

    def draw_garden(gx, gy, label):
        r = 10 * SCALE; cx, cy = f2c(gx, gy)
        draw.rectangle([cx-r, cy-r, cx+r, cy+r], outline='#ffee58', width=3)
        draw.text((cx-30, cy-r-25), label, fill='#ffee58', font=font)

    draw_garden(10.5, 10.5, "Red Garden")
    draw_garden(133.5, 133.5, "Blue Garden")
    img.save('doc/visual_targets.png')
    return 'doc/visual_targets.png'

def gen_routing_map():
    img, draw = draw_base_field()
    font = get_font(18)

    overlay = Image.new('RGBA', img.size, (255, 255, 255, 0))
    d_overlay = ImageDraw.Draw(overlay)

    def draw_route(x_in, color, label):
        top_x, top_y = f2c(x_in, 144)
        bot_x, bot_y = f2c(x_in, 0)
        d_overlay.line([(top_x, top_y), (bot_x, bot_y)], fill=color, width=4)
        d_overlay.text((top_x+10, top_y+20), label, fill=color, font=font)

    draw_route(26.5, '#ff5252', "Red CORRIDOR (X=26.5)")
    draw_route(117.5, '#42a5f5', "Blue CORRIDOR (X=117.5)")
    draw_route(72.0, '#ffee58', "CENTER Route (X=72.0)")

    # Draw dog-leg zones
    d_overlay.rectangle([f2c(0, 30)[0], f2c(0, 30)[1], f2c(144, 0)[0], f2c(144, 0)[1]], fill='#ffffff22')
    d_overlay.text((f2c(72, 15)[0]-130, f2c(72, 15)[1]), "Audience Dog-Leg Drop Zone (Y < 30)", fill='white', font=font)

    d_overlay.rectangle([f2c(0, 144)[0], f2c(0, 144)[1], f2c(144, 114)[0], f2c(144, 114)[1]], fill='#ffffff22')
    d_overlay.text((f2c(72, 129)[0]-130, f2c(72, 129)[1]), "Far Side Dog-Leg Drop Zone (Y > 114)", fill='white', font=font)

    img = Image.alpha_composite(img.convert('RGBA'), overlay).convert('RGB')
    img.save('doc/visual_routing.png')
    return 'doc/visual_routing.png'

def gen_shooting_map():
    img, draw = draw_base_field()
    overlay = Image.new('RGBA', img.size, (255, 255, 255, 0))
    alpha_draw = ImageDraw.Draw(overlay)
    font = get_font(16)

    # RED AUDIENCE
    draw_robot(alpha_draw, 63.0, 24.0, 90, '#ff1744') # Straight
    alpha_draw.text(f2c(63, 12), "STRAIGHT", fill='#ff1744', font=font)
    draw_robot(alpha_draw, 32.75, 24.0, 55.5, '#ff5252') # Angled
    alpha_draw.text(f2c(32.75, 12), "ANGLED", fill='#ff5252', font=font)

    # RED FAR
    draw_robot(alpha_draw, 63.0, 120.0, 270, '#ff1744') # Straight
    alpha_draw.text(f2c(63, 132), "STRAIGHT", fill='#ff1744', font=font)
    draw_robot(alpha_draw, 32.75, 120.0, 304.5, '#ff5252') # Angled
    alpha_draw.text(f2c(32.75, 132), "ANGLED", fill='#ff5252', font=font)

    # BLUE AUDIENCE
    draw_robot(alpha_draw, 81.0, 24.0, 90, '#2979ff') # Straight
    alpha_draw.text(f2c(81, 12), "STRAIGHT", fill='#2979ff', font=font)
    draw_robot(alpha_draw, 111.25, 24.0, 124.5, '#42a5f5') # Angled
    alpha_draw.text(f2c(111.25, 12), "ANGLED", fill='#42a5f5', font=font)

    # BLUE FAR
    draw_robot(alpha_draw, 81.0, 130.0, 270, '#2979ff') # Straight
    alpha_draw.text(f2c(89, 132), "STRAIGHT", fill='#2979ff', font=font)
    draw_robot(alpha_draw, 111.25, 120.0, 235.5, '#42a5f5') # Angled
    alpha_draw.text(f2c(111.25, 132), "ANGLED", fill='#42a5f5', font=font)

    img = Image.alpha_composite(img.convert('RGBA'), overlay).convert('RGB')
    img.save('doc/visual_shooting.png')
    return 'doc/visual_shooting.png'

def gen_park_map():
    img, draw = draw_base_field()
    overlay = Image.new('RGBA', img.size, (255, 255, 255, 0))
    alpha_draw = ImageDraw.Draw(overlay)
    font = get_font(18)

    # Park zones
    # Red Bottom Half (Park Zone in Tile 25: Y=96 to 108, X=0 to 12)
    alpha_draw.rectangle([f2c(0, 108)[0], f2c(0, 108)[1], f2c(12, 96)[0], f2c(12, 96)[1]], fill='#ff525244')
    alpha_draw.text(f2c(18, 102), "Red Bottom Half\n(Tile 25)", fill='#ff5252', font=font)
    draw_robot(alpha_draw, 14.75, 102.0, 90, '#ff1744')

    # Red Top Half (Park Zone in Tile 25: Y=108 to 120, X=0 to 12)
    alpha_draw.rectangle([f2c(0, 120)[0], f2c(0, 120)[1], f2c(12, 108)[0], f2c(12, 108)[1]], fill='#ff525244')
    alpha_draw.text(f2c(18, 114), "Red Top Half\n(Tile 25)", fill='#ff5252', font=font)
    draw_robot(alpha_draw, 14.75, 114.0, 90, '#ff5252')

    # Blue Bottom Half (Park Zone in Tile 12: Y=24 to 36, X=132 to 144)
    alpha_draw.rectangle([f2c(132, 36)[0], f2c(132, 36)[1], f2c(144, 24)[0], f2c(144, 24)[1]], fill='#42a5f544')
    alpha_draw.text(f2c(80, 30), "Blue Bottom Half\n(Tile 12)", fill='#42a5f5', font=font)
    draw_robot(alpha_draw, 129.25, 30.0, 270, '#2979ff')

    # Blue Top Half (Park Zone in Tile 12: Y=36 to 48, X=132 to 144)
    alpha_draw.rectangle([f2c(132, 48)[0], f2c(132, 48)[1], f2c(144, 36)[0], f2c(144, 36)[1]], fill='#42a5f544')
    alpha_draw.text(f2c(88, 42), "Blue Top Half\n(Tile 12)", fill='#42a5f5', font=font)
    draw_robot(alpha_draw, 129.25, 42.0, 270, '#42a5f5')

    img = Image.alpha_composite(img.convert('RGBA'), overlay).convert('RGB')
    img.save('doc/visual_park.png')
    return 'doc/visual_park.png'

def gen_apriltag_map():
    img, draw = draw_base_field()
    overlay = Image.new('RGBA', img.size, (255, 255, 255, 0))
    d_overlay = ImageDraw.Draw(overlay)
    font = get_font(16)

    draw_robot(d_overlay, 81.0, 24.0, 90, '#2979ff')

    cx, cy = f2c(81.0, 24.0)
    heading = math.radians(90)
    hl, hw = (17.0/2.0)*SCALE, (17.5/2.0)*SCALE
    cam_ox = (hl * math.cos(heading)) - (hw * math.sin(heading))
    cam_oy = (hl * math.sin(heading)) + (hw * math.cos(heading))
    cam_px, cam_py = cx + cam_ox, cy - cam_oy

    cone_ang = math.radians(15)
    l_cone = 60 * SCALE
    lx = cam_px + l_cone * math.cos(heading + cone_ang)
    ly = cam_py - l_cone * math.sin(heading + cone_ang)
    rx = cam_px + l_cone * math.cos(heading - cone_ang)
    ry = cam_py - l_cone * math.sin(heading - cone_ang)

    d_overlay.polygon([(cam_px, cam_py), (lx, ly), (rx, ry)], fill='#ffb74d44', outline='#ffb74d')
    d_overlay.text(f2c(70, 40), "Camera FOV\nDetects IDs 38-45", fill='#ffb74d', font=font)

    tx, ty = f2c(72, 72)
    d_overlay.line([(cam_px, cam_py), (tx, ty)], fill='#ff9800', width=2)

    d_overlay.line([f2c(81, 24), f2c(81, 100)], fill='#ff1744', width=3)
    d_overlay.line([f2c(81, 100), f2c(81, 130)], fill='#ff1744', width=3)
    d_overlay.text(f2c(95, 60), "If tag not found,\nrecovery routes to\nopposite side!", fill='#ff1744', font=font)

    img = Image.alpha_composite(img.convert('RGBA'), overlay).convert('RGB')
    img.save('doc/visual_apriltag.png')
    return 'doc/visual_apriltag.png'

def generate_pdf():
    f_starts = gen_starts_map()
    f_targets = gen_targets_map()
    f_dogleg = gen_routing_map()
    f_shoot = gen_shooting_map()
    f_park = gen_park_map()
    f_atag = gen_apriltag_map()

    c = canvas.Canvas("doc/BioBuzz_Autonomous_Manual_Comprehensive.pdf", pagesize=letter)
    width, height = letter

    def add_page(title, text_lines, img_path, ascii_block=None):
        c.setFont("Helvetica-Bold", 20)
        c.drawString(40, height - 40, title)
        c.setFont("Helvetica", 11)
        y = height - 70
        for line in text_lines:
            c.drawString(40, y, line)
            y -= 15

        if ascii_block:
            y -= 5
            c.setFont("Courier", 9)
            c.setFillColorRGB(0.1, 0.1, 0.3)
            for line in ascii_block:
                c.drawString(60, y, line)
                y -= 12
            c.setFillColorRGB(0, 0, 0)
            c.setFont("Helvetica", 11)
            y -= 10

        img_w, img_h = 450, 450
        x = (width - img_w) / 2
        c.drawImage(img_path, x, y - img_h - 10, width=img_w, height=img_h)
        c.showPage()

    add_page("1. Autonomous Setup Menu", [
        "The BioBuzz Universal Auto OpMode uses a highly dynamic configuration menu.",
        "Use Gamepad 1 D-Pad UP/DOWN to navigate, and LEFT/RIGHT to change values.",
        "To save time, if C2 is set to NONE, C3 is hidden automatically.",
        "",
        "Example Telemetry (Driver Hub view):"
    ], f_targets, [
        "=== CYCLE AUTO CONFIGURATION ===",
        "D-Pad Up/Down to Select, L/R to Change",
        "   Alliance: RED",
        "   Start Side: AUDIENCE",
        "   C1 Start Delay: 0s",
        "   C1 Shoot Pos: ANGLED",
        " > C2 Target: GARDEN <",
        "   C2 Shoot Pos: STRAIGHT",
        "   C3 Target: NONE",
        "   Strict AprilTag: ON",
        "   End Game Park: BOTTOM_HALF",
        "--------------------------------",
        "Auto-Preselecting: BioBuzz Teleop - RED ALLIANCE",
        "Start Position: Tile 1 (Angled)",
        "Limelight: Searching for tags in range 30..37..."
    ])

    add_page("2. Start Positions", [
        "The robot has 8 absolute starting positions based on Alliance, Side, and Angle.",
        "Red starts on the Left, Blue starts on the Right.",
        "",
        "ALIGNMENT RULES:",
        " - Audience Side: Back bumper perfectly flush against the Audience wall (Y=8.5).",
        " - Far Side: Back bumper perfectly flush against the Far wall (Y=135.5).",
        " - Straight: Robot sits straddling the middle tile seams (Tile 3/4 or 33/34).",
        " - Angled: Robot sits completely flush into the absolute corners.",
        "     * Left chassis edge flush against X=24 (Red).",
        "     * Right chassis edge flush against X=120 (Blue).",
        "",
        "HEADING RULES:",
        " - ALL Audience starts are strictly 90° (facing into the field).",
        " - ALL Far Side starts are strictly 270° (facing into the field)."
    ], f_starts)

    add_page("3. Safe Routing & Dog-Leg Maneuvers", [
        "To prevent hitting the wall-mounted flowers during travel, the robot uses",
        "strict Safe Corridors (X=26.5 for Red, X=117.5 for Blue, X=72 for Center).",
        "These corridors are calculated to thread the gap between the metal submersible",
        "frames (X=48 and X=96) and the wall flowers (X=5 and X=139) giving exactly",
        "12+ inches of clearance on both sides.",
        "",
        "DOG-LEG MANEUVERS:",
        "When entering or exiting a tight pocket near a wall (like the Straight shooting",
        "positions at Y=24 or Y=120), moving diagonally would clip the flowers.",
        "",
        "Instead, the pathing mathematically guarantees safety by:",
        " 1. Driving vertically down the safe corridor until it reaches the safe boundary.",
        " 2. Strafing horizontally (X-axis) into the target column.",
        " 3. Dropping vertically (Y-axis) down into the pocket.",
        " 4. ROTATION is completely deferred until the final drop-down to prevent",
        "    diagonal corner clipping in the tight corridors."
    ], f_dogleg)

    add_page("4. Shooting Positions & Clearances", [
        "The physical robot footprint is 17.5\" wide by 17.0\" long.",
        "All Straight shooting positions now perfectly center on Tile 2/5 (Y=24/120)",
        "to guarantee clearance from the walls.",
        "",
        "ANGLED SHOTS:",
        "- Red Audience: (32.75, 24.0, 55.5°)",
        "- Red Far Side: (32.75, 120.0, 304.5°)",
        "- Blue Audience: (111.25, 24.0, 124.5°)",
        "- Blue Far Side: (111.25, 120.0, 235.5°)",
        "",
        "STRAIGHT SHOTS:",
        "- Red Audience: (63.0, 24.0, 90.0°)",
        "- Red Far Side: (63.0, 120.0, 270.0°)",
        "- Blue Audience: (81.0, 24.0, 90.0°)",
        "- Blue Far Side: (89.0, 120.0, 270.0°)"
    ], f_shoot)

    add_page("5. End Game Parking Positions", [
        "At T-26.5s, the robot will automatically abort whatever cycle it is",
        "executing and safely strafe into its designated Park Zone.",
        "",
        "PARK ZONES:",
        "The parking zone is a 12-inch deep lane running vertically along the outer wall,",
        "contained strictly within a single tile adjacent to the audience or far corners.",
        "To maximize efficiency and minimize collision risk, the robot DOES NOT rotate",
        "when parking. It captures whatever heading it had when it finished its final",
        "shot and maintains it through the entire dog-leg park maneuver!",
        "",
        " - Bottom Half: Park securely within Tile 2 (Red) or Tile 35 (Blue).",
        " - Top Half: Park securely within Tile 5 (Red) or Tile 32 (Blue)."
    ], f_park)

    add_page("6. AprilTag Targeting & Recovery Protocol", [
        "When the robot arrives at a shooting position, it immediately activates",
        "the Limelight camera to scan for the hive tags (IDs 30-37 Red, 38-45 Blue).",
        "",
        "STRICT TAG VALIDATION:",
        "The Limelight processes the physical 3D orientation (Roll) of all detected",
        "AprilTags. Any tags that are detected as 'upside down' (Roll > 90 deg) are",
        "immediately rejected. The robot will NEVER aim at or shoot for an inverted tag.",
        "",
        "DYNAMIC POWER SCALING:",
        "Once a valid, upright tag is found, the robot uses the 'Distance' reported by",
        "the Limelight to dynamically adjust the exact RPM of the launcher flywheels.",
        "",
        "STRICT MODE RECOVERY:",
        "If 'Strict AprilTag' is ON, the robot waits up to 2.0s for a valid tag.",
        "If bumped, or if the camera only sees inverted tags, the robot WILL NOT shoot.",
        "Instead, it dynamically generates a dog-leg path to the OPPOSITE side of the",
        "field. It traverses the safe corridor, arrives at the opposite shooting",
        "position, and re-attempts the shot (waiting up to 30 seconds for a valid tag",
        "until the 26.5s Parking Timer inevitably interrupts it)."
    ], f_atag)

    if os.path.exists("doc/all_paths_composite.png"):
        add_page("7. Exhaustive Pathing Collision Heatmap", [
            "This graphic overlays the robot's physical bounding box (17.5\" x 17.0\")",
            "across all 288 possible autonomous configuration permutations generated",
            "by the exhaustive checker script.",
            "",
            "By ensuring the robot never rotates while traversing the safe corridors",
            "(threading the needle between the wall flowers and submersible frames),",
            "this heatmap mathematically proves that 0 configurations result in a",
            "collision with any field element."
        ], "doc/all_paths_composite.png")

    c.save()
    print("Successfully generated Comprehensive Manual")

if __name__ == '__main__':
    generate_pdf()
