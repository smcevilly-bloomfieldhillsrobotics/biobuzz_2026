import re

with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

render_logic = """        if "SHOOT" in action:
            parts = action.split("_")
            if parts[-1].isdigit():
                shoot_progress = int(parts[-1]) / 35.0
                r_c = math.cos(math.radians(rh))
                r_s = math.sin(math.radians(rh))
                r_cx, r_cy = field_to_canvas(rx, ry)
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
                for offset in [0, 0.2, 0.4, 0.6, 0.8]:
                    p = (shoot_progress * 5 + offset) % 1.0
                    if p > 0:
                        draw_projectile(draw, r_cx, r_cy, rh, 60.0, p)
        elif "INTAKE" in action:
            r_cx, r_cy = field_to_canvas(rx, ry)
            pulse = int(action.split("_")[-1]) % 10 / 10.0
            r_front_x = r_cx + (ROBOT_L / 2.0 * SCALE) * math.cos(math.radians(rh))
            r_front_y = r_cy - (ROBOT_L / 2.0 * SCALE) * math.sin(math.radians(rh))
            draw.ellipse([r_front_x - 15 - 10*pulse, r_front_y - 15 - 10*pulse, r_front_x + 15 + 10*pulse, r_front_y + 15 + 10*pulse], outline="#00e676", width=3)

        draw.text((15, 25), title, fill="#ffffff")"""

content = re.sub(
    r'        if "SHOOT" in action:.*?draw\.text\(\(15, 25\), title, fill="#ffffff"\)',
    render_logic,
    content,
    flags=re.DOTALL
)

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(content)
