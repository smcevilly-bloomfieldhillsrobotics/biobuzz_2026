with open('auto_generator_visual_gui.py', 'r', encoding='utf-8') as f:
    c = f.read()

render_code = """        self.draw_robot(x, y, h, is_active=True, arm_down=arm_down)

        if is_shooting:
            for offset in [0, 0.2, 0.4, 0.6, 0.8]:
                p = (shoot_progress + offset) % 1.0
                if p > 0:
                    self.draw_projectile(x, y, h, 60.0, p)

        self.canvas.create_text(20, 20, text=f"TIMELAPSE: Moving to Waypoint {wp_idx}", fill="#00e676", font=("Arial", 14, "bold"), anchor="w")"""

search_code = """        self.draw_robot(x, y, h, is_active=True, arm_down=arm_down)

        self.canvas.create_text(20, 20, text=f"TIMELAPSE: Moving to Waypoint {wp_idx}", fill="#00e676", font=("Arial", 14, "bold"), anchor="w")"""

c = c.replace(search_code, render_code)

with open('auto_generator_visual_gui.py', 'w', encoding='utf-8') as f:
    f.write(c)