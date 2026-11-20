import re

with open('auto_generator_visual_gui.py', 'r') as f:
    content = f.read()

new_methods = """
    def draw_robot(self, x, y, heading, is_active=False, arm_down=False):
        import math
        c = math.cos(math.radians(heading))
        s = math.sin(math.radians(heading))

        def tf(f, l):
            fx = x + f * c - l * s
            fy = y + f * s + l * c
            return self.field_to_canvas(fx, fy)

        L = 16.875 / 2
        W = 15.25 / 2
        e = 2.0 / 2

        body = [tf(L, W), tf(L, -W), tf(-L, -W), tf(-L, W)]
        ext = [tf(e, W), tf(e, W + 0), tf(-e, W + 0), tf(-e, W)]
        nose = [tf(L + 3, 0), tf(L - 2, 3), tf(L - 2, -3)]

        fill_color = "#ffcc00" if is_active else "#99ccff"
        stipple = "" if is_active else "gray50"

        if arm_down:
            armOut, armWidth, armOffset = 3.25, 6.0, 0.0
            arm = [tf(L + armOut, armOffset + armWidth / 2), tf(L + armOut, armOffset - armWidth / 2),
                   tf(L, armOffset - armWidth / 2), tf(L, armOffset + armWidth / 2)]
            arm_flat = [coord for pt in arm for coord in pt]
            self.canvas.create_polygon(arm_flat, fill="#e2367a", outline="#990000", width=2)

        body_flat = [coord for pt in body for coord in pt]
        self.canvas.create_polygon(body_flat, fill=fill_color, outline="#886600", width=2, stipple=stipple)

        ext_flat = [coord for pt in ext for coord in pt]
        self.canvas.create_polygon(ext_flat, fill="#886600", outline="#886600")

        nose_flat = [coord for pt in nose for coord in pt]
        self.canvas.create_polygon(nose_flat, fill="#000000", outline="#000000")

    def draw_static_field(self):
        zones = [
            {"x": 0, "y": 96.5, "w": 11, "h": 23, "color": "#ee3333", "label": "load"},
            {"x": 133, "y": 24.5, "w": 11, "h": 23, "color": "#3366ee", "label": "load"},
            {"x": 0, "y": 0, "w": 23, "h": 2, "color": "#ee3333", "label": "garden"},
            {"x": 121, "y": 142, "w": 23, "h": 2, "color": "#3366ee", "label": "garden"},
        ]
        for z in zones:
            x1, y1 = self.field_to_canvas(z["x"], z["y"] + z["h"])
            x2, y2 = self.field_to_canvas(z["x"] + z["w"], z["y"])
            self.canvas.create_rectangle(x1, y1, x2, y2, fill=z["color"], stipple="gray25", outline=z["color"], width=2)
            self.canvas.create_text((x1+x2)/2, (y1+y2)/2, text=z["label"], fill=z["color"], font=("Arial", 8))

        flowers = [{"wall": "rear", "at": 48}, {"wall": "blue", "at": 96}, {"wall": "audience", "at": 96}, {"wall": "red", "at": 48}]
        d, w = 4.9, 5.9 / 2
        for f in flowers:
            if f["wall"] == "rear": x0, y0, x1, y1 = f["at"] - w, 144.0 - d, f["at"] + w, 144.0
            elif f["wall"] == "audience": x0, y0, x1, y1 = f["at"] - w, 0, f["at"] + w, d
            elif f["wall"] == "red": x0, y0, x1, y1 = 0, f["at"] - w, d, f["at"] + w
            else: x0, y0, x1, y1 = 144.0 - d, f["at"] - w, 144.0, f["at"] + w
            cx1, cy1 = self.field_to_canvas(x0, y1)
            cx2, cy2 = self.field_to_canvas(x1, y0)
            self.canvas.create_rectangle(cx1, cy1, cx2, cy2, fill="#44cc44", outline="#226600", width=2, stipple="gray50")
            self.canvas.create_oval((cx1+cx2)/2 - 5, (cy1+cy2)/2 - 5, (cx1+cx2)/2 + 5, (cy1+cy2)/2 + 5, fill="#eeee33", outline="#888800")

        hx1, hy1 = self.field_to_canvas(47.0, 46.0+52.0)
        hx2, hy2 = self.field_to_canvas(47.0+50.0, 46.0)
        self.canvas.create_rectangle(hx1, hy1, hx2, hy2, fill="", outline="#555555", width=2, dash=(6,4))
        self.canvas.create_text((hx1+hx2)/2, hy1-10, text="HIVE frame", fill="#555555", font=("Arial", 10))

        cells = [
            {"x": 50, "y": 80, "w": 19, "h": 17.5, "color": "#ee3333", "up": False, "tags": "30-33"},
            {"x": 49, "y": 52.5, "w": 19.5, "h": 17.5, "color": "#ee3333", "up": True, "tags": "34-37"},
            {"x": 74.5, "y": 74, "w": 21, "h": 18.5, "color": "#3366ee", "up": True, "tags": "42-45"},
            {"x": 74.5, "y": 47, "w": 21, "h": 17, "color": "#3366ee", "up": False, "tags": "38-41"},
        ]
        for c in cells:
            x1, y1 = self.field_to_canvas(c["x"], c["y"]+c["h"])
            x2, y2 = self.field_to_canvas(c["x"]+c["w"], c["y"])
            stip = "gray50" if c["up"] else "gray12"
            wid = 3 if c["up"] else 1
            self.canvas.create_rectangle(x1, y1, x2, y2, fill=c["color"], stipple=stip, outline=c["color"], width=wid)
            t = "UP" if c["up"] else "down"
            self.canvas.create_text((x1+x2)/2, (y1+y2)/2, text=f"{t} tags {c['tags']}", font=("Arial", 8, "bold" if c["up"] else "normal"))

    def redraw_field(self):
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

        for idx, wp in enumerate(self.waypoints):
            self.draw_robot(wp["x"], wp["y"], wp["heading"], is_active=(idx == self.selected_waypoint_idx), arm_down=("Servo down" in wp.get("action", "")))
            cx, cy = self.field_to_canvas(wp["x"], wp["y"])
            self.canvas.create_text(cx, cy - 14, text=f"#{idx+1}", fill="#ffffff", font=("Arial", 8, "bold"))

        if self.selected_waypoint_idx is None:
            self.draw_robot(self.robot_x, self.robot_y, self.robot_heading, is_active=True)
"""

old_redraw = re.search(r'    def redraw_field\(self\):.*?    def on_canvas_click', content, re.DOTALL)
if old_redraw:
    content = content[:old_redraw.start()] + new_methods + '\n    def on_canvas_click' + content[old_redraw.end():]

editor_ui = r"""
        self.waypoint_listbox = tk.Listbox(editor_frame, width=38, height=18, font=("Courier", 9), bg="#13161f", fg="#00e676", selectbackground="#37474f")
        self.waypoint_listbox.pack(pady=5)

        head_frame = tk.Frame(editor_frame, bg="#2b2e38")
        head_frame.pack(fill=tk.X, pady=2)
        tk.Label(head_frame, text="Robot Heading (°):", bg="#2b2e38", fg="#ffffff").pack(side=tk.LEFT)
        self.heading_var = tk.DoubleVar(value=90.0)
        heading_entry = tk.Entry(head_frame, textvariable=self.heading_var, width=8)
        heading_entry.pack(side=tk.LEFT, padx=5)
        heading_entry.bind('<KeyRelease>', self.on_heading_change)
"""

content = re.sub(r'        self\.waypoint_listbox = tk\.Listbox\(editor_frame,.*?self\.waypoint_listbox\.pack\(pady=5\)', editor_ui, content, flags=re.DOTALL)

heading_change_method = """
    def on_heading_change(self, event):
        try:
            self.robot_heading = self.heading_var.get()
            if self.selected_waypoint_idx is not None:
                self.waypoints[self.selected_waypoint_idx]["heading"] = self.robot_heading
            self.redraw_field()
        except tk.TclError:
            pass

    def on_waypoint_select
"""
content = re.sub(r'    def on_waypoint_select', heading_change_method, content, flags=re.DOTALL)

with open('auto_generator_visual_gui.py', 'w') as f:
    f.write(content)