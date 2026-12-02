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

        # Dynamic layout configuration
        W, H = 550, 550  # Smaller Canvas
        self.base_img = draw_field()
        self.base_img = self.base_img.resize((W, H), Image.LANCZOS)
        self.W, self.H = W, H
        self.frames_data = []
        self.animating = False

        try: self.font = ImageFont.truetype('arial.ttf', 20)
        except: self.font = ImageFont.load_default()

        self.create_ui()
        self.update_path()

    def create_ui(self):
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('TFrame', background="#14151e")
        style.configure('Card.TFrame', background="#1e1f2b", relief="groove", borderwidth=2)
        style.configure('TLabel', background="#1e1f2b", foreground="#ffffff", font=('Arial', 10))
        style.configure('Header.TLabel', background="#1e1f2b", foreground="#42a5f5", font=('Arial', 11, 'bold'))

        top_ctrl = ttk.Frame(self.root)
        top_ctrl.pack(pady=10, padx=10, fill='x')

        # --- CARDS LAYOUT ---
        # Global
        c_glob = ttk.Frame(top_ctrl, style='Card.TFrame')
        c_glob.pack(side='left', padx=5, fill='y', expand=True)
        ttk.Label(c_glob, text="GLOBAL", style='Header.TLabel').pack(pady=5)
        self.v_al = tk.StringVar(value='RED')
        ttk.Combobox(c_glob, textvariable=self.v_al, values=['RED', 'BLUE'], width=10, state='readonly').pack(padx=5, pady=2)
        self.v_side = tk.StringVar(value='AUDIENCE')
        ttk.Combobox(c_glob, textvariable=self.v_side, values=['AUDIENCE', 'FAR_SIDE'], width=10, state='readonly').pack(padx=5, pady=2)

        # Cycle 1
        c1 = ttk.Frame(top_ctrl, style='Card.TFrame')
        c1.pack(side='left', padx=5, fill='y', expand=True)
        ttk.Label(c1, text="C1 (Preload)", style='Header.TLabel').pack(pady=5)
        ttk.Label(c1, text="Shoot Pos:").pack()
        self.v_c1_shoot = tk.StringVar(value='ANGLED')
        ttk.Combobox(c1, textvariable=self.v_c1_shoot, values=['STRAIGHT', 'ANGLED'], width=12, state='readonly').pack(padx=5, pady=2)

        # Cycle 2
        c2 = ttk.Frame(top_ctrl, style='Card.TFrame')
        c2.pack(side='left', padx=5, fill='y', expand=True)
        ttk.Label(c2, text="C2 (Pickup 1)", style='Header.TLabel').pack(pady=5)
        ttk.Label(c2, text="Target:").pack()
        self.v_c2_tgt = tk.StringVar(value='GARDEN')
        ttk.Combobox(c2, textvariable=self.v_c2_tgt, values=['NONE', 'GARDEN', 'FLOWER_1', 'FLOWER_2', 'FLOWER_3', 'FLOWER_4'], width=11, state='readonly').pack(padx=2, pady=2)
        ttk.Label(c2, text="Route:").pack()
        self.v_c2_rt = tk.StringVar(value='CORRIDOR')
        ttk.Combobox(c2, textvariable=self.v_c2_rt, values=['CORRIDOR', 'CENTER'], width=11, state='readonly').pack(padx=2, pady=2)
        ttk.Label(c2, text="Side:").pack()
        self.v_c2_sd = tk.StringVar(value='AUDIENCE')
        ttk.Combobox(c2, textvariable=self.v_c2_sd, values=['AUDIENCE', 'FAR_SIDE'], width=11, state='readonly').pack(padx=2, pady=2)
        ttk.Label(c2, text="Shoot Pos:").pack()
        self.v_c2_sh = tk.StringVar(value='STRAIGHT')
        ttk.Combobox(c2, textvariable=self.v_c2_sh, values=['STRAIGHT', 'ANGLED'], width=11, state='readonly').pack(padx=2, pady=2)

        # Cycle 3
        c3 = ttk.Frame(top_ctrl, style='Card.TFrame')
        c3.pack(side='left', padx=5, fill='y', expand=True)
        ttk.Label(c3, text="C3 (Pickup 2)", style='Header.TLabel').pack(pady=5)
        ttk.Label(c3, text="Target:").pack()
        self.v_c3_tgt = tk.StringVar(value='NONE')
        ttk.Combobox(c3, textvariable=self.v_c3_tgt, values=['NONE', 'FLOWER_1', 'FLOWER_2', 'FLOWER_3', 'FLOWER_4'], width=11, state='readonly').pack(padx=2, pady=2)
        ttk.Label(c3, text="Route:").pack()
        self.v_c3_rt = tk.StringVar(value='CENTER')
        ttk.Combobox(c3, textvariable=self.v_c3_rt, values=['CORRIDOR', 'CENTER'], width=11, state='readonly').pack(padx=2, pady=2)
        ttk.Label(c3, text="Side:").pack()
        self.v_c3_sd = tk.StringVar(value='AUDIENCE')
        ttk.Combobox(c3, textvariable=self.v_c3_sd, values=['AUDIENCE', 'FAR_SIDE'], width=11, state='readonly').pack(padx=2, pady=2)
        ttk.Label(c3, text="Shoot Pos:").pack()
        self.v_c3_sh = tk.StringVar(value='STRAIGHT')
        ttk.Combobox(c3, textvariable=self.v_c3_sh, values=['STRAIGHT', 'ANGLED'], width=11, state='readonly').pack(padx=2, pady=2)

        # Park
        cp = ttk.Frame(top_ctrl, style='Card.TFrame')
        cp.pack(side='left', padx=5, fill='y', expand=True)
        ttk.Label(cp, text="End Game", style='Header.TLabel').pack(pady=5)
        ttk.Label(cp, text="Park Zone:").pack()
        self.v_p_tgt = tk.StringVar(value='BOTTOM_HALF')
        ttk.Combobox(cp, textvariable=self.v_p_tgt, values=['NONE', 'TOP_HALF', 'BOTTOM_HALF'], width=12, state='readonly').pack(padx=2, pady=2)
        ttk.Label(cp, text="Route:").pack()
        self.v_p_rt = tk.StringVar(value='CORRIDOR')
        ttk.Combobox(cp, textvariable=self.v_p_rt, values=['CORRIDOR', 'CENTER'], width=12, state='readonly').pack(padx=2, pady=2)

        # Bind all comboboxes to update
        for cb in top_ctrl.winfo_children():
            for child in cb.winfo_children():
                if isinstance(child, ttk.Combobox):
                    child.bind('<<ComboboxSelected>>', lambda e: self.update_path())

        # Canvas and Scrubber
        main_view = ttk.Frame(self.root)
        main_view.pack(fill='both', expand=True, pady=10)

        self.canvas = tk.Canvas(main_view, width=self.W, height=self.H, bg="#14151e", highlightthickness=0)
        self.canvas.pack(side='left', padx=20)
        self.image_item = self.canvas.create_image(self.W//2, self.H//2)

        right_panel = ttk.Frame(main_view)
        right_panel.pack(side='left', fill='both', expand=True, padx=10)

        self.lbl_status = tk.Label(right_panel, text="Status: Ready", bg="#14151e", fg="#00e676", font=('Arial', 14, 'bold'))
        self.lbl_status.pack(pady=20)

        ttk.Label(right_panel, text="Interactive Timeline Scrub:").pack(pady=10)
        self.scrubber = ttk.Scale(right_panel, from_=0, to=100, orient='horizontal', command=self.on_scrub)
        self.scrubber.pack(fill='x', padx=10)

        btn_play = ttk.Button(right_panel, text="Play / Pause", command=self.toggle_play)
        btn_play.pack(pady=10)

        btn_export = ttk.Button(right_panel, text="Export Trace (Debug)", command=self.export_trace)
        btn_export.pack(pady=10)

        btn_push = ttk.Button(right_panel, text="Push Config to Robot", command=self.export_config_to_robot)
        btn_push.pack(pady=10)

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

    def export_config_to_robot(self):
        import json
        import subprocess

        cfg_dict = {
            "alliance": self.sel['Alliance'],
            "startSide": self.sel['Start Side'],
            "startDelay": 0,
            "c1Shoot": self.sel['C1 Shoot Pos'],
            "cycle2_target": self.sel['C2 Target'],
            "cycle2_shootPos": self.sel['C2 Shoot Pos'],
            "cycle3_target": self.sel['C3 Target'],
            "cycle3_shootPos": self.sel['C3 Shoot Pos'],
            "strictAprilTag": True,
            "parkTarget": self.sel['End Game Park']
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

    # --- MATH LOGIC ABSTRACTION ---
    def get_start_pose(self, shoot_type, side):
        is_blue = self.v_al.get() == 'BLUE'
        is_aud = side == 'AUDIENCE'
        if not is_blue:
            if is_aud: return (63, 8.5, 90) if shoot_type == 'STRAIGHT' else (32.75, 8.5, 90)
            else: return (63, 135.5, 270) if shoot_type == 'STRAIGHT' else (32.75, 135.5, 270)
        else:
            if is_aud: return (81, 8.5, 90) if shoot_type == 'STRAIGHT' else (111.25, 8.5, 90)
            else: return (81, 135.5, 270) if shoot_type == 'STRAIGHT' else (111.25, 135.5, 270)

    def get_shoot_pose(self, shoot_type, side):
        is_blue = self.v_al.get() == 'BLUE'
        is_aud = side == 'AUDIENCE'
        if not is_blue:
            if is_aud: return (63, 14.0, 90) if shoot_type == 'STRAIGHT' else (32.75, 24, 55.5)
            else: return (63, 130.0, 270) if shoot_type == 'STRAIGHT' else (32.75, 120, 304.5)
        else:
            if is_aud: return (81, 14.0, 90) if shoot_type == 'STRAIGHT' else (111.25, 24, 124.5)
            else: return (81, 130.0, 270) if shoot_type == 'STRAIGHT' else (111.25, 120, 235.5)

    def get_route_x(self, route, side):
        is_blue = self.v_al.get() == 'BLUE'
        is_aud = side == 'AUDIENCE'
        if route == 'CENTER': return 72.0
        # Corridor logic based on side
        if not is_blue: return 36.0 if is_aud else 36.0 # simplified
        else: return 108.0 if is_aud else 108.0

    def lerp(self, p1, p2, frames=10, action='MOVE'):
        res = []
        for i in range(frames):
            t = i / max(1, (frames - 1))
            res.append((p1[0] + (p2[0]-p1[0])*t, p1[1] + (p2[1]-p1[1])*t, p1[2] + (p2[2]-p1[2])*t, action))
        return res

    def get_target_loc(self, target):
        is_blue = self.v_al.get() == 'BLUE'
        if target == 'GARDEN': return (133.5, 133.5, 90) if is_blue else (10.5, 10.5, 270)
        f_num = int(target.split('_')[1])
        if f_num==1: return (46.8, 119.5, 90)
        if f_num==2: return (119.5, 94.8, 0)
        if f_num==3: return (94.5, 24.5, 270)
        if f_num==4: return (24.5, 47.0, 180)

    def get_target_scoop(self, target):
        f_num = int(target.split('_')[1])
        if f_num==1: return (46.8, 134.0, 90)
        if f_num==2: return (134.0, 94.8, 0)
        if f_num==3: return (94.5, 10.0, 270)
        if f_num==4: return (10.0, 47.0, 180)

    def generate_keyframes(self):
        kf = []

        # CYCLE 1 (PRELOAD)
        c1_start = self.get_start_pose(self.v_c1_shoot.get(), self.v_side.get())
        c1_shoot = self.get_shoot_pose(self.v_c1_shoot.get(), self.v_side.get())
        kf.append((c1_start[0], c1_start[1], c1_start[2], 'MOVE'))

        if c1_start != c1_shoot:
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

            # Traverse to target
            if target == 'GARDEN':
                # Custom Garden routing matching UniversalAutoOpMode (shootToOriginCornerPaths)
                if current_pose[0] < 72: # Red
                    p1 = (current_pose[0], 36.0, 90)
                    p2 = (42.75, 36.0, 270)
                else: # Blue
                    p1 = (current_pose[0], 108.0, 270)
                    p2 = (101.25, 108.0, 90)

                kf.extend(self.lerp(current_pose, p1, 10, 'MOVE'))
                kf.extend(self.lerp(p1, p2, 10, 'MOVE'))
                kf.extend(self.lerp(p2, tgt_pose, 10, 'MOVE'))
            else:
                # Dog-leg routing matching UniversalAutoOpMode generateSegment
                safe_fy = current_pose[1]
                if safe_fy < 30.0: safe_fy = 30.0
                elif safe_fy > 114.0: safe_fy = 114.0

                safe_ty = tgt_pose[1]
                if safe_ty < 30.0: safe_ty = 30.0
                elif safe_ty > 114.0: safe_ty = 114.0

                if safe_fy != current_pose[1]:
                    kf.extend(self.lerp(current_pose, (current_pose[0], safe_fy, current_pose[2]), 5, 'MOVE'))

                kf.extend(self.lerp((current_pose[0], safe_fy, current_pose[2]), (rx, safe_fy, current_pose[2]), 5, 'MOVE'))
                kf.extend(self.lerp((rx, safe_fy, current_pose[2]), (rx, safe_ty, tgt_pose[2]), 10, 'MOVE'))

                if safe_ty != tgt_pose[1]:
                    kf.extend(self.lerp((rx, safe_ty, tgt_pose[2]), (tgt_pose[0], safe_ty, tgt_pose[2]), 5, 'MOVE'))
                    kf.extend(self.lerp((tgt_pose[0], safe_ty, tgt_pose[2]), tgt_pose, 5, 'MOVE'))
                else:
                    kf.extend(self.lerp((rx, safe_ty, tgt_pose[2]), tgt_pose, 5, 'MOVE'))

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
                safe_y = next_shoot[1]
                if safe_y < 30.0: safe_y = 30.0
                elif safe_y > 114.0: safe_y = 114.0

                safe_curr_y = tgt_pose[1]
                if safe_curr_y < 30.0: safe_curr_y = 30.0
                elif safe_curr_y > 114.0: safe_curr_y = 114.0

                # To maintain > 12" clearance from flowers, use Corridor X for opposite side traverses
                return_rx = 42.75 if next_shoot[0] < 72.0 else 101.25

                if safe_curr_y != tgt_pose[1]:
                    kf.extend(self.lerp(tgt_pose, (tgt_pose[0], safe_curr_y, tgt_pose[2]), 5, 'MOVE'))

                if next_shoot[0] < 72: # Red
                    p1 = (42.75, safe_curr_y, 270)
                else: # Blue
                    p1 = (101.25, safe_curr_y, 90)

                kf.extend(self.lerp((tgt_pose[0], safe_curr_y, tgt_pose[2]), p1, 5, 'MOVE'))

                # IMPORTANT DOG LEG FIX: Drive to the safe Y FIRST on the corridor before dropping in X!
                kf.extend(self.lerp(p1, (return_rx, safe_y, p1[2]), 10, 'MOVE'))

                # THEN strafe horizontally at safe_y, and drop into the pocket vertically
                if safe_y != next_shoot[1]:
                    kf.extend(self.lerp((return_rx, safe_y, p2[2]), (next_shoot[0], safe_y, next_shoot[2]), 5, 'MOVE'))
                    kf.extend(self.lerp((next_shoot[0], safe_y, next_shoot[2]), next_shoot, 5, 'MOVE'))
                else:
                    kf.extend(self.lerp((return_rx, safe_y, p2[2]), (next_shoot[0], safe_y, next_shoot[2]), 10, 'MOVE'))
            else:
                return_rx = 42.75 if next_shoot[0] < 72.0 else 101.25
                safe_y = next_shoot[1]
                if safe_y < 30.0: safe_y = 30.0
                elif safe_y > 114.0: safe_y = 114.0

                safe_curr_y = tgt_pose[1]
                if safe_curr_y < 30.0: safe_curr_y = 30.0
                elif safe_curr_y > 114.0: safe_curr_y = 114.0

                if safe_curr_y != tgt_pose[1]:
                    kf.extend(self.lerp(tgt_pose, (tgt_pose[0], safe_curr_y, tgt_pose[2]), 5, 'MOVE'))

                kf.extend(self.lerp((tgt_pose[0], safe_curr_y, tgt_pose[2]), (return_rx, safe_curr_y, tgt_pose[2]), 5, 'MOVE'))

                # IMPORTANT DOG LEG FIX: Drive to the safe Y FIRST on the corridor before dropping in X!
                kf.extend(self.lerp((return_rx, safe_curr_y, tgt_pose[2]), (return_rx, safe_y, tgt_pose[2]), 10, 'MOVE'))
                kf.extend(self.lerp((return_rx, safe_y, tgt_pose[2]), (return_rx, safe_y, next_shoot[2]), 5, 'MOVE'))

                if safe_y != next_shoot[1]:
                    # FIRST strafe horizontally to target X at the safe Y coordinate
                    kf.extend(self.lerp((return_rx, safe_y, next_shoot[2]), (next_shoot[0], safe_y, next_shoot[2]), 5, 'MOVE'))
                    # THEN drop down vertically into the target Y coordinate
                    kf.extend(self.lerp((next_shoot[0], safe_y, next_shoot[2]), next_shoot, 5, 'MOVE'))
                else:
                    kf.extend(self.lerp((return_rx, safe_y, next_shoot[2]), next_shoot, 10, 'MOVE'))

            kf.extend([(next_shoot[0], next_shoot[1], next_shoot[2], f'CAMERA_{i}') for i in range(5)])
            kf.extend([(next_shoot[0], next_shoot[1], next_shoot[2], f'SHOOT_{i}') for i in range(15)])
            current_pose = next_shoot

        process_cycle(self.v_c2_tgt.get(), self.v_c2_rt.get(), self.v_c2_sh.get(), self.v_c2_sd.get())
        process_cycle(self.v_c3_tgt.get(), self.v_c3_rt.get(), self.v_c3_sh.get(), self.v_c3_sd.get())

        # PARK
        pa = self.v_p_tgt.get()
        if pa != 'NONE':
            prx = self.get_route_x(self.v_p_rt.get(), self.v_side.get())
            is_blue = self.v_al.get() == 'BLUE'
            ty = 114 if pa == 'TOP_HALF' else 102
            if is_blue: ty = 42 if pa == 'TOP_HALF' else 30
            px = 18.0 if not is_blue else 126.0

            # Park while preserving the current cycle's heading (no rotation)
            ptheta = current_pose[2]

            # Dog-leg for Park to avoid Flower 1/3
            safe_py = current_pose[1]
            if safe_py < 30.0: safe_py = 30.0
            elif safe_py > 114.0: safe_py = 114.0

            if safe_py != current_pose[1]:
                kf.extend(self.lerp(current_pose, (current_pose[0], safe_py, current_pose[2]), 5, 'MOVE'))

            kf.extend(self.lerp((current_pose[0], safe_py, current_pose[2]), (prx, safe_py, current_pose[2]), 5, 'MOVE'))
            kf.extend(self.lerp((prx, safe_py, current_pose[2]), (prx, ty, current_pose[2]), 10, 'MOVE'))
            kf.extend(self.lerp((prx, ty, current_pose[2]), (prx, ty, ptheta), 5, 'MOVE'))
            kf.extend(self.lerp((prx, ty, ptheta), (px, ty, ptheta), 8, 'MOVE'))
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
        x, y, deg, action = self.frames_data[idx]
        frame = self.base_img.copy()
        draw = ImageDraw.Draw(frame)

        # Apply scaling mapping to drawing commands
        S = self.W / 800.0  # Scale down relative to 800x800 base field

        def f2c_mapped(x, y):
            cx, cy = f2c(x, y)
            return cx * S, cy * S

        cx, cy = f2c_mapped(x, y); r = 9.0 * SCALE * S
        rad = math.radians(deg); cos_h = math.cos(rad); sin_h = math.sin(rad)

        corners = [(-r, -r), (r, -r), (r, r), (-r, r)]
        rot_corners = [(cx + cx_o*cos_h + cy_o*sin_h, cy - (cx_o*sin_h - cy_o*cos_h)) for cx_o, cy_o in corners]

        robot_color = '#ffffff' if self.v_al.get() == 'RED' else '#90caf9'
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
