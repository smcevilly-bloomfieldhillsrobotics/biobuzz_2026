import math, os
import tkinter as tk
from tkinter import ttk
from PIL import Image, ImageDraw, ImageFont, ImageTk

W, H = 800, 800
MARGIN = 60
FIELD_SIZE = W - 2 * MARGIN
SCALE = FIELD_SIZE / 144.0

def f2c(x, y): return MARGIN + x * SCALE, H - MARGIN - y * SCALE

def draw_field():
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

    def draw_flower(cx_f, cy_f, col):
        r = 3.5 * SCALE; cx, cy = f2c(cx_f, cy_f)
        draw.ellipse([cx-r, cy-r, cx+r, cy+r], fill=col)
    draw_flower(3.5, 47.0, '#ff5252'); draw_flower(94.5, 3.5, '#42a5f5')
    draw_flower(140.5, 94.8, '#42a5f5'); draw_flower(46.8, 140.5, '#ff5252')

    # Draw Metal Bars (Submersible Hive Frames)
    # Right side of Tile 14 (X: 24-48, Y: 72-96) & Tile 20 (X: 24-48, Y: 48-72) -> X = 48, Y = 48 to 96
    mb1_top = f2c(48, 96); mb1_bot = f2c(48, 48)
    draw.line([mb1_top, mb1_bot], fill='#a9b7c6', width=4)
    # Left side of Tile 17 (X: 96-120, Y: 72-96) & Tile 23 (X: 96-120, Y: 48-72) -> X = 96, Y = 48 to 96
    mb2_top = f2c(96, 96); mb2_bot = f2c(96, 48)
    draw.line([mb2_top, mb2_bot], fill='#a9b7c6', width=4)

    def draw_garden_balls(gx, gy):
        for ox, oy in [(-3,-3), (3,-3), (-3,3), (3,3)]:
            cx, cy = f2c(gx+ox, gy+oy); r = 1.75*SCALE
            draw.ellipse([cx-r, cy-r, cx+r, cy+r], fill='#ffee58')
    draw_garden_balls(10.5, 10.5); draw_garden_balls(133.5, 133.5)
    return img

class ProposalApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Cycle-Based Autonomous Architecture Proposal")
        self.root.geometry("1100x700")
        self.root.configure(bg="#14151e")

        W_canvas, H_canvas = 550, 550
        self.base_img = draw_field()
        self.base_img = self.base_img.resize((W_canvas, H_canvas), Image.LANCZOS)
        self.W, self.H = W_canvas, H_canvas
        self.frames_data = []
        self.animating = False

        self.menu_items = [
            {"key": "alliance", "name": "Alliance", "options": ["RED", "BLUE"], "val": "RED", "group": "GLOBAL"},
            {"key": "startSide", "name": "Start Side", "options": ["AUDIENCE", "FAR_SIDE"], "val": "AUDIENCE", "group": "GLOBAL"},
            {"key": "c1Shoot", "name": "C1 Shoot Pos", "options": ["STRAIGHT", "ANGLED"], "val": "ANGLED", "group": "CYCLE 1 (PRELOAD)"},
            {"key": "c2Target", "name": "C2 Target", "options": ["NONE", "GARDEN", "RED_PARK_SIDE", "RED_GARDEN_SIDE", "BLUE_GARDEN_SIDE", "BLUE_PARK_SIDE"], "val": "GARDEN", "group": "CYCLE 2 (PICKUP 1)"},
            {"key": "c2Route", "name": "C2 Route", "options": ["CORRIDOR", "CENTER"], "val": "CORRIDOR", "group": "CYCLE 2 (PICKUP 1)"},
            {"key": "c2Side", "name": "C2 Side", "options": ["AUDIENCE", "FAR_SIDE"], "val": "AUDIENCE", "group": "CYCLE 2 (PICKUP 1)"},
            {"key": "c2Shoot", "name": "C2 Shoot Pos", "options": ["STRAIGHT", "ANGLED"], "val": "STRAIGHT", "group": "CYCLE 2 (PICKUP 1)"},
            {"key": "c3Target", "name": "C3 Target", "options": ["NONE", "GARDEN", "RED_PARK_SIDE", "RED_GARDEN_SIDE", "BLUE_GARDEN_SIDE", "BLUE_PARK_SIDE"], "val": "NONE", "group": "CYCLE 3 (PICKUP 2)"},
            {"key": "c3Route", "name": "C3 Route", "options": ["CORRIDOR", "CENTER"], "val": "CENTER", "group": "CYCLE 3 (PICKUP 2)"},
            {"key": "c3Side", "name": "C3 Side", "options": ["AUDIENCE", "FAR_SIDE"], "val": "AUDIENCE", "group": "CYCLE 3 (PICKUP 2)"},
            {"key": "c3Shoot", "name": "C3 Shoot Pos", "options": ["STRAIGHT", "ANGLED"], "val": "STRAIGHT", "group": "CYCLE 3 (PICKUP 2)"},
            {"key": "parkTarget", "name": "Park Zone", "options": ["NONE", "TOP_HALF", "BOTTOM_HALF"], "val": "BOTTOM_HALF", "group": "END GAME"},
            {"key": "parkRoute", "name": "Park Route", "options": ["CORRIDOR", "CENTER"], "val": "CORRIDOR", "group": "END GAME"}
        ]

        self.active_menu_idx = 0
        self.visible_items = []

        self.create_ui()
        self.root.bind("<Up>", self.on_up)
        self.root.bind("<Down>", self.on_down)
        self.root.bind("<Left>", self.on_left)
        self.root.bind("<Right>", self.on_right)

        self.update_menu_visibility()
        self.update_path()

    def get_val(self, key):
        for item in self.menu_items:
            if item["key"] == key: return item["val"]
        return None

    def create_ui(self):
        style = ttk.Style()
        style.theme_use('clam')

        main_view = ttk.Frame(self.root)
        main_view.pack(fill='both', expand=True, pady=10, padx=10)

        # Left panel: Menu
        self.menu_frame = tk.Frame(main_view, bg="#14151e", width=350)
        self.menu_frame.pack(side='left', fill='y', padx=10)
        self.menu_frame.pack_propagate(False)

        self.lbl_menu_title = tk.Label(self.menu_frame, text="DRIVER HUB CFG", bg="#14151e", fg="#42a5f5", font=('Courier', 14, 'bold'))
        self.lbl_menu_title.pack(pady=(10, 20), anchor='w')

        self.menu_labels = []

        self.canvas = tk.Canvas(main_view, width=self.W, height=self.H, bg="#14151e", highlightthickness=0)
        self.canvas.pack(side='left', padx=20)
        self.image_item = self.canvas.create_image(self.W//2, self.H//2)

        right_panel = ttk.Frame(main_view)
        right_panel.pack(side='left', fill='both', expand=True, padx=10)

        self.lbl_status = tk.Label(right_panel, text="Status: Ready", bg="#14151e", fg="#00e676", font=('Courier', 14, 'bold'))
        self.lbl_status.pack(pady=20)

        self.lbl_telemetry = tk.Label(right_panel, text="", bg="#14151e", fg="#ffffff", font=('Courier', 10))
        self.lbl_telemetry.pack(pady=5)

        ttk.Label(right_panel, text="Interactive Timeline Scrub:", background="#14151e", foreground="#fff").pack(pady=10)
        self.scrubber = ttk.Scale(right_panel, from_=0, to=100, orient='horizontal', command=self.on_scrub)
        self.scrubber.pack(fill='x', padx=10)

        btn_play = ttk.Button(right_panel, text="Play / Pause", command=self.toggle_play)
        btn_play.pack(pady=10)

        btn_export = ttk.Button(right_panel, text="Export Trace (Debug)", command=self.export_trace)
        btn_export.pack(pady=10)

        btn_push = ttk.Button(right_panel, text="Push Config to Robot", command=self.export_config_to_robot)
        btn_push.pack(pady=10)

        btn_copy = ttk.Button(right_panel, text="Copy Config to Clipboard", command=self.copy_config_to_clipboard)
        btn_copy.pack(pady=10)

    def update_menu_visibility(self):
        al = self.get_val("alliance")
        for item in self.menu_items:
            if item["key"] == "c2Target":
                item["options"] = ["NONE", "GARDEN", "RED_PARK_SIDE", "RED_GARDEN_SIDE"] if al == "RED" else ["NONE", "GARDEN", "BLUE_GARDEN_SIDE", "BLUE_PARK_SIDE"]
                if item["val"] not in item["options"]: item["val"] = "NONE"
            elif item["key"] == "c3Target":
                item["options"] = ["NONE", "GARDEN", "RED_PARK_SIDE", "RED_GARDEN_SIDE"] if al == "RED" else ["NONE", "GARDEN", "BLUE_GARDEN_SIDE", "BLUE_PARK_SIDE"]
                if item["val"] not in item["options"]: item["val"] = "NONE"

        self.visible_items = []
        c2_tgt = self.get_val("c2Target")

        for item in self.menu_items:
            if item["key"].startswith("c3") and c2_tgt == "NONE":
                continue # Hide C3 if C2 is NONE
            self.visible_items.append(item)

        if self.active_menu_idx >= len(self.visible_items):
            self.active_menu_idx = len(self.visible_items) - 1

        self.render_menu()

    def render_menu(self):
        for lbl in self.menu_labels:
            lbl.destroy()
        self.menu_labels.clear()

        last_group = None

        for i, item in enumerate(self.visible_items):
            if item["group"] != last_group:
                lbl_grp = tk.Label(self.menu_frame, text=f"--- {item['group']} ---", bg="#14151e", fg="#8892b0", font=('Courier', 11, 'bold'))
                lbl_grp.pack(anchor='w', pady=(10, 2))
                self.menu_labels.append(lbl_grp)
                last_group = item["group"]

            cursor = ">" if i == self.active_menu_idx else " "
            color = "#ffffff" if i == self.active_menu_idx else "#a9b7c6"

            opts_str = f"[{item['val']}]"
            text = f"{cursor} {item['name'].ljust(15)} : {opts_str}"
            lbl = tk.Label(self.menu_frame, text=text, bg="#14151e", fg=color, font=('Courier', 11))
            lbl.pack(anchor='w', padx=5)
            self.menu_labels.append(lbl)

    def on_up(self, event):
        if self.active_menu_idx > 0:
            self.active_menu_idx -= 1
            self.render_menu()

    def on_down(self, event):
        if self.active_menu_idx < len(self.visible_items) - 1:
            self.active_menu_idx += 1
            self.render_menu()

    def on_left(self, event):
        item = self.visible_items[self.active_menu_idx]
        opts = item["options"]
        idx = opts.index(item["val"])
        if idx > 0:
            item["val"] = opts[idx - 1]
            self.update_menu_visibility()
            self.update_path()

    def on_right(self, event):
        item = self.visible_items[self.active_menu_idx]
        opts = item["options"]
        idx = opts.index(item["val"])
        if idx < len(opts) - 1:
            item["val"] = opts[idx + 1]
            self.update_menu_visibility()
            self.update_path()

    def on_scrub(self, val):
        self.animating = False
        idx = int(float(val))
        if idx < len(self.frames_data):
            self.render_frame_at(idx)

    def toggle_play(self):
        self.animating = not self.animating
        if self.animating: self.play_loop()

    def export_trace(self):
        import csv
        filename = "doc/auto_trace_debug.csv"
        with open(filename, mode='w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(["Frame", "Action", "Center_X", "Center_Y", "Heading_Deg", "FL_X", "FL_Y", "FR_X", "FR_Y", "BR_X", "BR_Y", "BL_X", "BL_Y"])

            hw = 17.5 / 2.0
            hl = 17.0 / 2.0

            for i, f in enumerate(self.frames_data):
                cx, cy, heading, action = f
                rad = math.radians(heading)
                cos_h, sin_h = math.cos(rad), math.sin(rad)

                pts = []
                for dx, dy in [(hl, -hw), (hl, hw), (-hl, hw), (-hl, -hw)]:
                    rx = cx + dx * cos_h - dy * sin_h
                    ry = cy + dx * sin_h + dy * cos_h
                    pts.extend([rx, ry])

                writer.writerow([i, action, cx, cy, heading] + pts)

        print(f"Trace successfully exported to {filename}.")
        self.lbl_telemetry.config(text=f"Trace Exported", fg="#00e676")

    def export_config_to_robot(self):
        import json
        import subprocess

        cfg_dict = {
            "alliance": self.get_val("alliance"),
            "startSide": self.get_val("startSide"),
            "startDelay": 0,
            "c1Shoot": self.get_val("c1Shoot"),
            "cycle2_target": self.get_val("c2Target"),
            "cycle2_route": self.get_val("c2Route"),
            "cycle2_shootPos": self.get_val("c2Shoot"),
            "cycle2_side": self.get_val("c2Side"),
            "cycle3_target": self.get_val("c3Target"),
            "cycle3_route": self.get_val("c3Route"),
            "cycle3_shootPos": self.get_val("c3Shoot"),
            "cycle3_side": self.get_val("c3Side"),
            "strictAprilTag": True,
            "parkTarget": self.get_val("parkTarget"),
            "parkRoute": self.get_val("parkRoute")
        }

        # 1. Save locally
        local_filename = "doc/auto_config.json"
        with open(local_filename, "w") as f:
            json.dump(cfg_dict, f, indent=4)

        print(f"Saved local config to {local_filename}")

        # 2. Push via ADB to the FTC FIRST folder
        print("Pushing to Robot Controller via ADB...")
        try:
            res = subprocess.run(["adb", "push", local_filename, "/sdcard/FIRST/auto_config.json"], capture_output=True, text=True)
            if res.returncode == 0:
                print("SUCCESS: Configuration pushed to robot!")
                self.lbl_telemetry.config(text="SUCCESS: Config Pushed via ADB", fg="#00e676")
            else:
                print(f"FAILED to push config:\n{res.stderr}")
                self.lbl_telemetry.config(text="ERROR: ADB Push Failed", fg="#ff5252")
        except Exception as e:
            print(f"ADB Error: {e}")
            self.lbl_telemetry.config(text="ERROR: ADB not found in PATH", fg="#ff5252")

    def copy_config_to_clipboard(self):
        import json
        cfg_dict = {
            "alliance": self.get_val("alliance"),
            "startSide": self.get_val("startSide"),
            "startDelay": 0,
            "c1Shoot": self.get_val("c1Shoot"),
            "cycle2_target": self.get_val("c2Target"),
            "cycle2_route": self.get_val("c2Route"),
            "cycle2_shootPos": self.get_val("c2Shoot"),
            "cycle2_side": self.get_val("c2Side"),
            "cycle3_target": self.get_val("c3Target"),
            "cycle3_route": self.get_val("c3Route"),
            "cycle3_shootPos": self.get_val("c3Shoot"),
            "cycle3_side": self.get_val("c3Side"),
            "strictAprilTag": True,
            "parkTarget": self.get_val("parkTarget"),
            "parkRoute": self.get_val("parkRoute")
        }

        json_str = json.dumps(cfg_dict, indent=4)

        self.root.clipboard_clear()
        self.root.clipboard_append(json_str)
        self.root.update() # Required to ensure clipboard stays after method exits

        self.lbl_telemetry.config(text="SUCCESS: Config copied to clipboard!", fg="#00e676")

    # --- MATH LOGIC ABSTRACTION ---
    def get_start_pose(self, shoot_type, side):
        is_blue = self.get_val("alliance") == 'BLUE'
        is_aud = side == 'AUDIENCE'
        if not is_blue:
            if is_aud: return (63.0, 8.5, 90.0) if shoot_type == 'STRAIGHT' else (32.75, 8.5, 90.0)
            else: return (63.0, 135.5, 270.0) if shoot_type == 'STRAIGHT' else (32.75, 135.5, 270.0)
        else:
            if is_aud: return (81.0, 8.5, 90.0) if shoot_type == 'STRAIGHT' else (111.25, 8.5, 90.0)
            else: return (81.0, 135.5, 270.0) if shoot_type == 'STRAIGHT' else (111.25, 135.5, 270.0)

    def get_shoot_pose(self, shoot_type, side):
        is_blue = self.get_val("alliance") == 'BLUE'
        is_aud = side == 'AUDIENCE'
        if not is_blue:
            if is_aud: return (63.0, 14.0, 90.0) if shoot_type == 'STRAIGHT' else (32.75, 24.0, 65.0)
            else: return (63.0, 130.0, 270.0) if shoot_type == 'STRAIGHT' else (32.75, 120.0, 304.5)
        else:
            if is_aud: return (81.0, 14.0, 90.0) if shoot_type == 'STRAIGHT' else (111.25, 24.0, 124.5)
            else: return (81.0, 130.0, 270.0) if shoot_type == 'STRAIGHT' else (111.25, 120.0, 235.5)

    def get_route_x(self, route, side):
        is_blue = self.get_val("alliance") == 'BLUE'
        if route == 'CENTER': return 72.0
        # Corridor logic maintaining > 6 inches of clearance from metal bars and wall flowers
        if not is_blue: return 26.5
        else: return 117.5

    def lerp(self, p1, p2, frames=10, action='MOVE'):
        res = []
        for i in range(frames):
            t = i / max(1, (frames - 1))
            res.append((p1[0] + (p2[0]-p1[0])*t, p1[1] + (p2[1]-p1[1])*t, p1[2] + (p2[2]-p1[2])*t, action))
        return res

    def get_target_loc(self, target):
        is_blue = self.get_val("alliance") == 'BLUE'
        if target == 'GARDEN': return (133.5, 133.5, 90) if is_blue else (10.5, 10.5, 270)
        if target == 'RED_PARK_SIDE': return (46.8, 119.5, 90)
        if target == 'BLUE_GARDEN_SIDE': return (119.5, 94.8, 0)
        if target == 'BLUE_PARK_SIDE': return (94.5, 24.5, 270)
        if target == 'RED_GARDEN_SIDE': return (24.5, 47.0, 180)
        return (10.5, 10.5, 270)

    def get_target_scoop(self, target):
        if target == 'RED_PARK_SIDE': return (46.8, 134.0, 90)
        if target == 'BLUE_GARDEN_SIDE': return (134.0, 94.8, 0)
        if target == 'BLUE_PARK_SIDE': return (94.5, 10.0, 270)
        if target == 'RED_GARDEN_SIDE': return (10.0, 47.0, 180)
        return (10.5, 10.5, 270)

    def generate_keyframes(self):
        kf = []

        # CYCLE 1 (PRELOAD)
        c1_start = self.get_start_pose(self.get_val("c1Shoot"), self.get_val("startSide"))
        c1_shoot = self.get_shoot_pose(self.get_val("c1Shoot"), self.get_val("startSide"))
        kf.append((c1_start[0], c1_start[1], c1_start[2], 'MOVE'))

        if c1_start != c1_shoot:
            if c1_start[2] != c1_shoot[2]:
                # If heading changes (Angled shot), move to Y=24/120 first keeping heading, THEN rotate to shoot
                y_intermediate = 24.0 if c1_start[1] < 72.0 else 120.0
                kf.extend(self.lerp(c1_start, (c1_start[0], y_intermediate, c1_start[2]), 10, 'MOVE'))
                kf.extend(self.lerp((c1_start[0], y_intermediate, c1_start[2]), c1_shoot, 5, 'MOVE'))
            else:
                kf.extend(self.lerp(c1_start, c1_shoot, 15, 'MOVE'))

        kf.extend([(c1_shoot[0], c1_shoot[1], c1_shoot[2], f'CAMERA_{i}') for i in range(5)])
        kf.extend([(c1_shoot[0], c1_shoot[1], c1_shoot[2], f'SHOOT_{i}') for i in range(15)])
        current_pose = c1_shoot

        # Helper to process a cycle
        def process_cycle(target, route, shoot_type, side):
            nonlocal current_pose
            if target == 'NONE': return

            rx = self.get_route_x(route, side)
            tgt_pose = self.get_target_loc(target)
            next_shoot = self.get_shoot_pose(shoot_type, side)

            # Helper for dog-leg logic (Matches UniversalAutoOpMode.kt)
            def get_safe_y(y_val):
                if y_val < 30.0: return 30.0
                if y_val > 114.0: return 114.0
                if 46.0 < y_val < 98.0:
                    return 106.0 if y_val > 72.0 else 38.0
                return y_val

            # Snapping logic at the start of any traverse to prevent non-orthogonal travel
            start_h = current_pose[2]
            snapped_h = round(start_h / 90.0) * 90.0
            if abs(start_h - snapped_h) > 0.1:
                kf.extend(self.lerp(current_pose, (current_pose[0], current_pose[1], snapped_h), 5, 'MOVE'))
                current_pose = (current_pose[0], current_pose[1], snapped_h)

            # Traverse to target
            if target == 'GARDEN':
                # Custom Garden routing matching UniversalAutoOpMode (shootToOriginCornerPaths)
                if current_pose[0] < 72: # Red
                    p1 = (current_pose[0], 36.0, current_pose[2])
                    p2 = (rx, 36.0, current_pose[2])
                    p3 = (10.5, 36.0, current_pose[2])
                    p4 = (10.5, 10.5, current_pose[2])
                else: # Blue
                    p1 = (current_pose[0], 108.0, current_pose[2])
                    p2 = (rx, 108.0, current_pose[2])
                    p3 = (133.5, 108.0, current_pose[2])
                    p4 = (133.5, 133.5, current_pose[2])

                kf.extend(self.lerp(current_pose, p1, 10, 'MOVE'))
                kf.extend(self.lerp(p1, p2, 10, 'MOVE'))
                kf.extend(self.lerp(p2, p3, 10, 'MOVE'))
                kf.extend(self.lerp(p3, p4, 10, 'MOVE'))
                # Rotate inside garden corner (safe)
                kf.extend(self.lerp(p4, tgt_pose, 5, 'MOVE'))
            else:
                # Dog-leg routing matching UniversalAutoOpMode generateSegment
                safe_fy = get_safe_y(current_pose[1])
                safe_ty = get_safe_y(tgt_pose[1])

                if safe_fy != current_pose[1]:
                    kf.extend(self.lerp(current_pose, (current_pose[0], safe_fy, current_pose[2]), 5, 'MOVE'))

                kf.extend(self.lerp((current_pose[0], safe_fy, current_pose[2]), (rx, safe_fy, current_pose[2]), 5, 'MOVE'))
                kf.extend(self.lerp((rx, safe_fy, current_pose[2]), (rx, safe_ty, current_pose[2]), 10, 'MOVE'))

                if safe_ty != tgt_pose[1]:
                    # Keep heading during X move
                    kf.extend(self.lerp((rx, safe_ty, current_pose[2]), (tgt_pose[0], safe_ty, current_pose[2]), 5, 'MOVE'))
                    # Drop vertically while keeping heading
                    kf.extend(self.lerp((tgt_pose[0], safe_ty, current_pose[2]), (tgt_pose[0], tgt_pose[1], current_pose[2]), 5, 'MOVE'))
                    # Rotate at the end
                    kf.extend(self.lerp((tgt_pose[0], tgt_pose[1], current_pose[2]), tgt_pose, 5, 'MOVE'))
                else:
                    kf.extend(self.lerp((rx, safe_ty, current_pose[2]), (tgt_pose[0], tgt_pose[1], current_pose[2]), 5, 'MOVE'))
                    kf.extend(self.lerp((tgt_pose[0], tgt_pose[1], current_pose[2]), tgt_pose, 5, 'MOVE'))

            # Intake / Scoop
            if target == 'GARDEN':
                kf.extend([(tgt_pose[0], tgt_pose[1], tgt_pose[2], 'INTAKE')]*15)
            else:
                scoop = self.get_target_scoop(target)
                kf.extend([(tgt_pose[0], tgt_pose[1], tgt_pose[2], 'SCOOP_DOWN')]*5)
                kf.extend(self.lerp(tgt_pose, scoop, 6, 'SCOOP_MOVE'))
                kf.extend([(scoop[0], scoop[1], scoop[2], 'SCOOP_DOWN_INTAKE')]*15) # 1.5s delay
                kf.extend(self.lerp(scoop, tgt_pose, 6, 'SCOOP_MOVE'))

            # Return & Shoot
            if target == 'GARDEN':
                safe_y = get_safe_y(next_shoot[1])
                safe_curr_y = get_safe_y(tgt_pose[1])

                # To maintain > 12" clearance from flowers, use Corridor X for opposite side traverses
                return_rx = 26.5 if next_shoot[0] < 72.0 else 117.5

                if safe_curr_y != tgt_pose[1]:
                    kf.extend(self.lerp(tgt_pose, (tgt_pose[0], safe_curr_y, tgt_pose[2]), 5, 'MOVE'))

                if next_shoot[0] < 72: # Red
                    p1 = (return_rx, safe_curr_y, tgt_pose[2])
                else: # Blue
                    p1 = (return_rx, safe_curr_y, tgt_pose[2])

                kf.extend(self.lerp((tgt_pose[0], safe_curr_y, tgt_pose[2]), p1, 5, 'MOVE'))

                # IMPORTANT DOG LEG FIX: Drive to the safe Y FIRST on the corridor before dropping in X!
                kf.extend(self.lerp(p1, (return_rx, safe_y, p1[2]), 10, 'MOVE'))

                # THEN strafe horizontally at safe_y, and drop into the pocket vertically
                if safe_y != next_shoot[1]:
                    # FIRST strafe horizontally to target X at the safe Y coordinate (KEEP START HEADING!)
                    kf.extend(self.lerp((return_rx, safe_y, tgt_pose[2]), (next_shoot[0], safe_y, tgt_pose[2]), 5, 'MOVE'))
                    # THEN drop down vertically into the target Y coordinate (KEEP START HEADING!)
                    kf.extend(self.lerp((next_shoot[0], safe_y, tgt_pose[2]), (next_shoot[0], next_shoot[1], tgt_pose[2]), 5, 'MOVE'))
                    # ROTATE AT END
                    kf.extend(self.lerp((next_shoot[0], next_shoot[1], tgt_pose[2]), next_shoot, 5, 'MOVE'))
                else:
                    kf.extend(self.lerp((return_rx, safe_y, tgt_pose[2]), (next_shoot[0], next_shoot[1], tgt_pose[2]), 10, 'MOVE'))
                    kf.extend(self.lerp((next_shoot[0], next_shoot[1], tgt_pose[2]), next_shoot, 5, 'MOVE'))
            else:
                return_rx = 26.5 if next_shoot[0] < 72.0 else 117.5
                safe_y = get_safe_y(next_shoot[1])
                safe_curr_y = get_safe_y(tgt_pose[1])

                if safe_curr_y != tgt_pose[1]:
                    kf.extend(self.lerp(tgt_pose, (tgt_pose[0], safe_curr_y, tgt_pose[2]), 5, 'MOVE'))

                kf.extend(self.lerp((tgt_pose[0], safe_curr_y, tgt_pose[2]), (return_rx, safe_curr_y, tgt_pose[2]), 5, 'MOVE'))

                # IMPORTANT DOG LEG FIX: Drive to the safe Y FIRST on the corridor before dropping in X!
                kf.extend(self.lerp((return_rx, safe_curr_y, tgt_pose[2]), (return_rx, safe_y, tgt_pose[2]), 10, 'MOVE'))

                if safe_y != next_shoot[1]:
                    # FIRST strafe horizontally to target X at the safe Y coordinate (KEEP START HEADING!)
                    kf.extend(self.lerp((return_rx, safe_y, tgt_pose[2]), (next_shoot[0], safe_y, tgt_pose[2]), 5, 'MOVE'))
                    # THEN drop down vertically into the target Y coordinate (KEEP START HEADING!)
                    kf.extend(self.lerp((next_shoot[0], safe_y, tgt_pose[2]), (next_shoot[0], next_shoot[1], tgt_pose[2]), 5, 'MOVE'))
                    # ROTATE AT END
                    kf.extend(self.lerp((next_shoot[0], next_shoot[1], tgt_pose[2]), next_shoot, 5, 'MOVE'))
                else:
                    kf.extend(self.lerp((return_rx, safe_y, tgt_pose[2]), (next_shoot[0], next_shoot[1], tgt_pose[2]), 10, 'MOVE'))
                    kf.extend(self.lerp((next_shoot[0], next_shoot[1], tgt_pose[2]), next_shoot, 5, 'MOVE'))

            kf.extend([(next_shoot[0], next_shoot[1], next_shoot[2], f'CAMERA_{i}') for i in range(5)])
            kf.extend([(next_shoot[0], next_shoot[1], next_shoot[2], f'SHOOT_{i}') for i in range(15)])
            current_pose = next_shoot

        process_cycle(self.get_val("c2Target"), self.get_val("c2Route"), self.get_val("c2Shoot"), self.get_val("c2Side"))
        process_cycle(self.get_val("c3Target"), self.get_val("c3Route"), self.get_val("c3Shoot"), self.get_val("c3Side"))

        # PARK
        pa = self.get_val("parkTarget")
        if pa != 'NONE':
            prx = self.get_route_x(self.get_val("parkRoute"), self.get_val("startSide"))
            is_blue = self.get_val("alliance") == 'BLUE'
            ty = 114.0 if pa == 'TOP_HALF' else 102.0
            if is_blue: ty = 42.0 if pa == 'TOP_HALF' else 30.0
            px = 14.75 if not is_blue else 129.25

            # Park while preserving the current cycle's heading (no rotation)
            ptheta = current_pose[2]

            # Helper for dog-leg logic
            def get_safe_y_park(y_val):
                if y_val < 30.0: return 30.0
                if y_val > 114.0: return 114.0
                if 39.0 < y_val < 105.0:
                    return 106.0 if y_val > 72.0 else 38.0
                return y_val

            # Dog-leg for Park to avoid Flower 1/3 and Submersible Frames
            safe_py = get_safe_y_park(current_pose[1])
            safe_pty = get_safe_y_park(ty)

            if safe_py != current_pose[1]:
                kf.extend(self.lerp(current_pose, (current_pose[0], safe_py, current_pose[2]), 5, 'MOVE'))

            kf.extend(self.lerp((current_pose[0], safe_py, current_pose[2]), (prx, safe_py, current_pose[2]), 5, 'MOVE'))
            kf.extend(self.lerp((prx, safe_py, current_pose[2]), (prx, safe_pty, current_pose[2]), 10, 'MOVE'))

            if safe_pty != ty:
                kf.extend(self.lerp((prx, safe_pty, current_pose[2]), (px, safe_pty, current_pose[2]), 5, 'MOVE'))
                kf.extend(self.lerp((px, safe_pty, current_pose[2]), (px, ty, ptheta), 5, 'MOVE'))
            else:
                kf.extend(self.lerp((prx, safe_pty, current_pose[2]), (px, ty, ptheta), 8, 'MOVE'))
            kf.extend([(px, ty, ptheta, 'PARK')]*15)

        return kf

    def get_frames_data(self):
        return self.generate_keyframes()

    def update_path(self):
        self.frames_data = self.generate_keyframes()
        self.scrubber.config(to=len(self.frames_data)-1)
        self.render_frame_at(0)

    def play_loop(self):
        if not self.animating: return
        idx = int(self.scrubber.get()) + 1
        if idx >= len(self.frames_data): idx = 0
        self.scrubber.set(idx)
        self.render_frame_at(idx)
        self.root.after(40, self.play_loop)

    def render_frame_at(self, idx):
        if not self.frames_data: return
        x, y, deg, action = self.frames_data[idx]
        frame = self.base_img.copy()
        draw = ImageDraw.Draw(frame)

        S = self.W / 800.0

        def f2c_mapped(x, y):
            cx, cy = f2c(x, y)
            return cx * S, cy * S

        cx, cy = f2c_mapped(x, y); r = 9.0 * SCALE * S
        rad = math.radians(deg); cos_h = math.cos(rad); sin_h = math.sin(rad)

        corners = [(-r, -r), (r, -r), (r, r), (-r, r)]
        rot_corners = [(cx + cx_o*cos_h + cy_o*sin_h, cy - (cx_o*sin_h - cy_o*cos_h)) for cx_o, cy_o in corners]

        robot_color = '#ffffff' if self.get_val("alliance") == 'RED' else '#90caf9'
        status_text = "DRIVING"; st_color = "#ffffff"

        if 'INTAKE' in action or 'SCOOP_DOWN_INTAKE' in action:
            draw.polygon(rot_corners, outline='#00e676', width=4)
            status_text = "INTAKE ACTIVE"; st_color = "#00e676"
        else:
            draw.polygon(rot_corners, outline=robot_color, width=2)

        fx = cx + r * cos_h; fy = cy - r * sin_h
        draw.line([(cx, cy), (fx, fy)], fill=robot_color, width=3)

        if 'SCOOP' in action:
            scoop_x = cx + (r + 7*SCALE*S) * cos_h; scoop_y = cy - (r + 7*SCALE*S) * sin_h
            draw.line([(fx, fy), (scoop_x, scoop_y)], fill='#ffd600', width=6)
            if 'INTAKE' in action: status_text = "SCOOPING & INTAKING"; st_color = "#00e676"
            else: status_text = "SCOOP DEPLOYED"; st_color = "#ffd600"

        if 'CAMERA' in action or 'SHOOT' in action:
            tx, ty = f2c_mapped(72, 72)
            cam_px = cx + (-4.0*SCALE*S * cos_h - -3.25*SCALE*S * sin_h)
            cam_py = cy - (-4.0*SCALE*S * sin_h + -3.25*SCALE*S * cos_h)
            draw.line([(cam_px, cam_py), (tx, ty)], fill='#ff9800', width=2)
            draw.ellipse([cam_px-3, cam_py-3, cam_px+3, cam_py+3], fill='#ff9800')

            if 'CAMERA' in action: status_text = "DETECTING TARGET..."; st_color = "#ff9800"
            if 'SHOOT' in action:
                status_text = "SHOOTING!"; st_color = "#00e676"
                progress = int(action.split('_')[1]) / 14.0
                draw.ellipse([cam_px+(tx-cam_px)*progress-3, cam_py+(ty-cam_py)*progress-3, cam_px+(tx-cam_px)*progress+3, cam_py+(ty-cam_py)*progress+3], fill='#00e676')

        if 'PARK' in action: status_text = "PARKED"; st_color = "#42a5f5"

        self.lbl_status.config(text=f"Status: {status_text}", fg=st_color)
        self.tk_img = ImageTk.PhotoImage(frame)
        self.canvas.itemconfig(self.image_item, image=self.tk_img)

if __name__ == '__main__':
    root = tk.Tk()
    app = ProposalApp(root)
    root.mainloop()
