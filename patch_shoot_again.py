import re

with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

draw_proj_func = """
def draw_projectile(draw, cx, cy, heading, distance, t):
    # Calculate position of the ball at time t (0.0 to 1.0)
    c = math.cos(math.radians(heading))
    s = math.sin(math.radians(heading))

    # Start at back of robot
    start_x = cx - (ROBOT_L/2.0 * SCALE) * c
    start_y = cy + (ROBOT_L/2.0 * SCALE) * s

    # End at distance
    end_x = start_x + (distance * SCALE) * c
    end_y = start_y - (distance * SCALE) * s

    # Current position
    curr_x = start_x + (end_x - start_x) * t
    curr_y = start_y + (end_y - start_y) * t

    draw.ellipse([curr_x - 4, curr_y - 4, curr_x + 4, curr_y + 4], fill="#ffff00", outline="#cc9900", width=2)
"""

if "def draw_projectile" not in content:
    content = content.replace("def draw_robot", draw_proj_func + "\ndef draw_robot")

# The rendering section
render_logic = """
        if "SHOOT" in action:
            # We want to show balls flying out the back of the robot.
            # Extract how far along we are in the shoot animation.
            parts = action.split("_")
            if parts[-1].isdigit():
                shoot_progress = int(parts[-1]) / 35.0 # Max length of shoot is usually 25 to 35 frames

                # Draw the Servo/Arm open! (pink block)
                r_c = math.cos(math.radians(rh))
                r_s = math.sin(math.radians(rh))
                r_cx, r_cy = field_to_canvas(rx, ry)

                # Arm sticking out the front right
                armOut = 3.25 * SCALE
                armWidth = 6.0 * SCALE
                L = (ROBOT_L / 2.0) * SCALE

                # draw the pink servo panel
                arm = [
                    (r_cx + (L + armOut) * r_c - (armWidth / 2) * r_s, r_cy - (L + armOut) * r_s - (armWidth / 2) * r_c),
                    (r_cx + (L + armOut) * r_c + (armWidth / 2) * r_s, r_cy - (L + armOut) * r_s + (armWidth / 2) * r_c),
                    (r_cx + L * r_c + (armWidth / 2) * r_s, r_cy - L * r_s + (armWidth / 2) * r_c),
                    (r_cx + L * r_c - (armWidth / 2) * r_s, r_cy - L * r_s - (armWidth / 2) * r_c)
                ]
                draw.polygon(arm, fill="#e2367a", outline="#990000")

                # Draw 5 balls streaming out the back
                for offset in [0, 0.2, 0.4, 0.6, 0.8]:
                    p = (shoot_progress * 5 + offset) % 1.0
                    if p > 0:
                        draw_projectile(draw, r_cx, r_cy, rh, 60.0, p)

        elif "INTAKE" in action:
            r_cx, r_cy = field_to_canvas(rx, ry)
            # draw a pulsing green ring at the front of the robot
            pulse = int(action.split("_")[-1]) % 10 / 10.0
            r_front_x = r_cx + (ROBOT_L / 2.0 * SCALE) * math.cos(math.radians(rh))
            r_front_y = r_cy - (ROBOT_L / 2.0 * SCALE) * math.sin(math.radians(rh))

            draw.ellipse([r_front_x - 15 - 10*pulse, r_front_y - 15 - 10*pulse, r_front_x + 15 + 10*pulse, r_front_y + 15 + 10*pulse], outline="#00e676", width=3)

        draw.text((15, 25), title, fill="#ffffff")
"""

content = re.sub(
    r'        if "SHOOT" in action and action\.split\("_"\)\[-1\]\.isdigit\(\):.*?draw\.text\(\(15, 25\), title, fill="#ffffff"\)',
    render_logic.strip(),
    content,
    flags=re.DOTALL
)

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(content)
