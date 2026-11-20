import re

with open('auto_generator_visual_gui.py', 'r', encoding='utf-8') as f:
    content = f.read()

# Add a draw_projectile method and update draw_robot to support it
# And update anim_step to trigger it

methods = """
    def draw_projectile(self, x, y, heading, distance, t):
        import math
        # Calculate position of the ball at time t (0.0 to 1.0)
        c = math.cos(math.radians(heading))
        s = math.sin(math.radians(heading))

        # Start at back of robot
        start_x = x - (16.875/2) * c
        start_y = y - (16.875/2) * s

        # End at distance
        end_x = start_x - distance * c
        end_y = start_y - distance * s

        # Current position
        curr_x = start_x + (end_x - start_x) * t
        curr_y = start_y + (end_y - start_y) * t

        cx, cy = self.field_to_canvas(curr_x, curr_y)
        self.canvas.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill="#ffff00", outline="#cc9900", width=2)

    def anim_step(self):
"""

content = content.replace("    def anim_step(self):", methods)

anim_build_logic = """
            # Pause at waypoint
            action = w2.get("action", "")
            if "Shoot" in action or "feed" in action:
                # Add shooting animation frames (balls flying)
                for f in range(25):
                    self.anim_frames.append((w2["x"], w2["y"], w2["heading"], "Servo down" in action, i+2, True, f/25.0))
            else:
                for _ in range(15):
                    self.anim_frames.append((w2["x"], w2["y"], w2["heading"], "Servo down" in action, i+2, False, 0))
"""

content = re.sub(
    r'# Pause at waypoint.*?self\.current_anim_frame = 0',
    anim_build_logic + '                \n        self.current_anim_frame = 0',
    content,
    flags=re.DOTALL
)

anim_append_update = """
                self.anim_frames.append((x, y, h, arm_down, i+2, False, 0))
"""

content = content.replace('self.anim_frames.append((x, y, h, arm_down, i+2))', anim_append_update.strip())

anim_run_logic = """
        x, y, h, arm_down, wp_idx, is_shooting, shoot_progress = self.anim_frames[self.current_anim_frame]

        self.canvas.delete("all")
"""

content = content.replace('        x, y, h, arm_down, wp_idx = self.anim_frames[self.current_anim_frame]\n        \n        self.canvas.delete("all")', anim_run_logic)

shoot_render = """
        self.draw_robot(x, y, h, is_active=True, arm_down=arm_down)

        if is_shooting:
            # Draw multiple balls at different progress stages to look like a stream
            for offset in [0, 0.2, 0.4, 0.6, 0.8]:
                p = (shoot_progress + offset) % 1.0
                if p > 0:
                    self.draw_projectile(x, y, h, 60.0, p)

        self.canvas.create_text(20, 20, text=f"TIMELAPSE: Moving to Waypoint {wp_idx}", fill="#00e676", font=("Arial", 14, "bold"), anchor="w")
"""

content = content.replace('        self.draw_robot(x, y, h, is_active=True, arm_down=arm_down)\n        \n        self.canvas.create_text(20, 20, text=f"TIMELAPSE: Moving to Waypoint {wp_idx}", fill="#00e676", font=("Arial", 14, "bold"), anchor="w")', shoot_render)

with open('auto_generator_visual_gui.py', 'w', encoding='utf-8') as f:
    f.write(content)
