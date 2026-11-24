import re

with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

draw_proj_func = """
def draw_projectile(draw, cx, cy, heading, distance, t):
    import math
    c = math.cos(math.radians(heading))
    s = math.sin(math.radians(heading))
    start_x = cx - (16.875/2.0 * 5) * c
    start_y = cy + (16.875/2.0 * 5) * s
    end_x = start_x + (distance * 5) * c
    end_y = start_y - (distance * 5) * s
    curr_x = start_x + (end_x - start_x) * t
    curr_y = start_y + (end_y - start_y) * t
    draw.ellipse([curr_x - 4, curr_y - 4, curr_x + 4, curr_y + 4], fill="#ffff00", outline="#cc9900", width=2)
"""
if 'def draw_projectile' not in content:
    content = content.replace('def draw_robot', draw_proj_func + '\ndef draw_robot')

render_logic = """        if "SHOOT" in action and action.split("_")[-1].isdigit():
            shoot_idx = int(action.split("_")[-1])
            r_cx, r_cy = field_to_canvas(rx, ry)

            # draw the pink servo panel
            r_c = math.cos(math.radians(rh))
            r_s = math.sin(math.radians(rh))
            armOut = 3.25 * SCALE
            armWidth = 6.0 * SCALE
            L = (ROBOT_L / 2.0) * SCALE
            arm = [
                (r_cx + (L + armOut) * r_c - (armWidth / 2) * r_s, r_cy - (L + armOut) * r_s - (armWidth / 2) * r_c),
                (r_cx + (L + armOut) * r_c + (armWidth / 2) * r_s, r_cy - (L + armOut) * r_s + (armWidth / 2) * r_c),
                (r_cx + L * r_c + (armWidth / 2) * r_s, r_cy - L * r_s + (armWidth / 2) * r_c),
                (r_cx + L * r_c - (armWidth / 2) * r_s, r_cy - L * r_s - (armWidth / 2) * r_c)
            ]
            draw.polygon(arm, fill="#e2367a", outline="#990000")

            for b in range(4):
                phase = ((shoot_idx + b * 7) % 28) / 28.0
                draw_projectile(draw, r_cx, r_cy, rh, 60.0, phase)

        elif "INTAKE" in action:
            r_cx, r_cy = field_to_canvas(rx, ry)
            pulse = int(action.split("_")[-1]) % 10 / 10.0
            r_front_x = r_cx + (ROBOT_L / 2.0 * SCALE) * math.cos(math.radians(rh))
            r_front_y = r_cy - (ROBOT_L / 2.0 * SCALE) * math.sin(math.radians(rh))
            draw.ellipse([r_front_x - 15 - 10*pulse, r_front_y - 15 - 10*pulse, r_front_x + 15 + 10*pulse, r_front_y + 15 + 10*pulse], outline="#00e676", width=3)"""

content = re.sub(
    r'        if "SHOOT" in action and action\.split\("_"\)\[-1\]\.isdigit\(\):.*?elif "INTAKE" in action:.*?draw\.ellipse\(\[r_cx - 15, r_cy - 15, r_cx \+ 15, r_cy \+ 15\], outline="#00e676", width=3\)',
    render_logic.strip("\n"),
    content,
    flags=re.DOTALL
)

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(content)
