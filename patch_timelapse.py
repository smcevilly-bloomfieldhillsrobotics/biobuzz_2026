import re

with open('auto_generator_visual_gui.py', 'r', encoding='utf-8') as f:
    content = f.read()

ui_code = """
        # Animation Frame
        anim_frame = tk.Frame(editor_frame, bg="#2b2e38")
        anim_frame.pack(fill=tk.X, pady=5)
        self.btn_animate = tk.Button(anim_frame, text="▶ Play Timelapse", bg="#059669", fg="#ffffff", font=("Arial", 10, "bold"), command=self.play_timelapse)
        self.btn_animate.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        # Right Column: Generated Code Output"""

content = content.replace("        # Right Column: Generated Code Output", ui_code)

methods = """
    def play_timelapse(self):
        import math
        if hasattr(self, 'is_animating') and self.is_animating:
            self.is_animating = False
            self.btn_animate.config(text="▶ Play Timelapse", bg="#059669")
            return

        if len(self.waypoints) < 2:
            messagebox.showinfo("Timelapse", "Need at least 2 waypoints to animate.")
            return

        self.is_animating = True
        self.btn_animate.config(text="■ Stop Timelapse", bg="#dc2626")
        self.anim_frames = []

        # Build frames
        for i in range(len(self.waypoints) - 1):
            w1 = self.waypoints[i]
            w2 = self.waypoints[i+1]

            dx = w2["x"] - w1["x"]
            dy = w2["y"] - w1["y"]
            dh = w2["heading"] - w1["heading"]
            # normalize angle
            dh = (dh + 180) % 360 - 180

            dist = math.hypot(dx, dy)
            steps = max(int(dist / 1.5), int(abs(dh) / 3.0), 10)

            for step in range(steps):
                t = step / float(steps)
                x = w1["x"] + dx * t
                y = w1["y"] + dy * t
                h = w1["heading"] + dh * t
                arm_down = "Servo down" in w1.get("action", "") or "Servo down" in w2.get("action", "")
                self.anim_frames.append((x, y, h, arm_down, i+2))

            # Pause at waypoint
            for _ in range(15):
                self.anim_frames.append((w2["x"], w2["y"], w2["heading"], "Servo down" in w2.get("action", ""), i+2))

        self.current_anim_frame = 0
        self.anim_step()

    def anim_step(self):
        if not hasattr(self, 'is_animating') or not self.is_animating or self.current_anim_frame >= len(self.anim_frames):
            self.is_animating = False
            self.btn_animate.config(text="▶ Play Timelapse", bg="#059669")
            self.redraw_field()
            return

        x, y, h, arm_down, wp_idx = self.anim_frames[self.current_anim_frame]

        self.canvas.delete("all")
        for col in range(6):
            for row in range(6):
                x1, y1 = self.field_to_canvas(col * 24.0, (row + 1) * 24.0)
                x2, y2 = self.field_to_canvas((col + 1) * 24.0, row * 24.0)
                fill_color = "#2b2e38" if (col + row) % 2 == 0 else "#232630"
                self.canvas.create_rectangle(x1, y1, x2, y2, fill=fill_color, outline="#3e4354")
                t_num = row * 6 + col + 1
                self.canvas.create_text(x1 + 14, y1 + 12, text=f"T{t_num}", fill="#545b70", font=("Arial", 8))

        self.draw_static_field()

        if len(self.waypoints) > 1:
            pts = []
            for wp in self.waypoints:
                cx, cy = self.field_to_canvas(wp["x"], wp["y"])
                pts.extend([cx, cy])
            self.canvas.create_line(pts, fill="#00e676", width=2, dash=(4, 2))

        self.draw_robot(x, y, h, is_active=True, arm_down=arm_down)

        self.canvas.create_text(20, 20, text=f"TIMELAPSE: Moving to Waypoint {wp_idx}", fill="#00e676", font=("Arial", 14, "bold"), anchor="w")

        self.current_anim_frame += 1
        self.root.after(30, self.anim_step)

if __name__"""

content = content.replace('if __name__', methods)

with open('auto_generator_visual_gui.py', 'w', encoding='utf-8') as f:
    f.write(content)
