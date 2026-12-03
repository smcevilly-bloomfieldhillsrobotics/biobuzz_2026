import tkinter as tk
from tkinter import ttk
from PIL import Image, ImageTk
import os
import json
import threading

class AutoShowcaseApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Autonomous Showcase")
        self.root.geometry("850x950")
        self.root.configure(bg="#14151e")

        self.gif_dir = os.path.abspath('doc/gifs')
        os.makedirs(self.gif_dir, exist_ok=True)

        with open(os.path.join(self.gif_dir, 'combos.json'), 'r') as f:
            self.combos = json.load(f)

        self.anim_id = None
        self.frames = []
        self.frame_idx = 0

        self.create_widgets()

    def create_widgets(self):
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('TFrame', background="#14151e")
        style.configure('TLabel', background="#14151e", foreground="#ffffff", font=('Arial', 12))
        style.configure('TCombobox', font=('Arial', 12))

        control_frame = ttk.Frame(self.root)
        control_frame.pack(pady=10, padx=10, fill='x')

        ttk.Label(control_frame, text="Alliance:").grid(row=0, column=0, padx=5, pady=5, sticky='w')
        self.alliance_var = tk.StringVar()
        self.alliance_cb = ttk.Combobox(control_frame, textvariable=self.alliance_var, state="readonly", values=['RED', 'BLUE'])
        self.alliance_cb.grid(row=0, column=1, padx=5, pady=5)
        self.alliance_cb.set('RED')
        self.alliance_cb.bind('<<ComboboxSelected>>', self.on_alliance_change)

        ttk.Label(control_frame, text="Start Position:").grid(row=0, column=2, padx=5, pady=5, sticky='w')
        self.start_var = tk.StringVar()
        self.start_cb = ttk.Combobox(control_frame, textvariable=self.start_var, state="readonly")
        self.start_cb.grid(row=0, column=3, padx=5, pady=5)

        ttk.Label(control_frame, text="Pickup Target:").grid(row=1, column=0, padx=5, pady=5, sticky='w')
        self.pickup_var = tk.StringVar()
        self.pickup_cb = ttk.Combobox(control_frame, textvariable=self.pickup_var, state="readonly",
                                      values=['NONE', 'GARDEN', 'RED_PARK_SIDE', 'BLUE_GARDEN_SIDE', 'BLUE_PARK_SIDE', 'RED_GARDEN_SIDE'])
        self.pickup_cb.grid(row=1, column=1, padx=5, pady=5)
        self.pickup_cb.set('GARDEN')
        self.pickup_cb.bind('<<ComboboxSelected>>', self.on_change)

        ttk.Label(control_frame, text="Park Section:").grid(row=1, column=2, padx=5, pady=5, sticky='w')
        self.park_var = tk.StringVar()
        self.park_cb = ttk.Combobox(control_frame, textvariable=self.park_var, state="readonly", values=['TOP_HALF', 'BOTTOM_HALF'])
        self.park_cb.grid(row=1, column=3, padx=5, pady=5)
        self.park_cb.set('BOTTOM_HALF')
        self.park_cb.bind('<<ComboboxSelected>>', self.on_change)

        self.canvas = tk.Canvas(self.root, width=800, height=800, bg="#14151e", highlightthickness=0)
        self.canvas.pack(pady=10)

        self.on_alliance_change(None)

    def on_alliance_change(self, event):
        if self.alliance_var.get() == 'RED':
            self.start_cb['values'] = ['RED_GARDEN_3_TILES', 'RED_GARDEN_2_TILES', 'BLUE_GARDEN_3_TILES']
            if self.start_var.get() not in self.start_cb['values']:
                self.start_cb.set('RED_GARDEN_3_TILES')
        else:
            self.start_cb['values'] = ['BLUE_GARDEN_3_TILES', 'BLUE_GARDEN_2_TILES', 'RED_GARDEN_3_TILES']
            if self.start_var.get() not in self.start_cb['values']:
                self.start_cb.set('BLUE_GARDEN_3_TILES')
        self.start_cb.bind('<<ComboboxSelected>>', self.on_change)
        self.on_change(None)

    def on_change(self, event):
        al = self.alliance_var.get()
        sp = self.start_var.get()
        pk = self.pickup_var.get()
        pa = self.park_var.get()

        filename = f"{al}_{sp}_{pk}_{pa}.gif"
        path = os.path.join(self.gif_dir, filename)

        if self.anim_id:
            self.root.after_cancel(self.anim_id)
            self.anim_id = None

        if os.path.exists(path):
            self.load_gif(path)
        else:
            self.canvas.delete("all")
            self.canvas.create_text(400, 400, text="Generating Animation... Please wait.", fill="white", font=('Arial', 20))
            t = threading.Thread(target=self.generate_and_load, args=(al, sp, pk, pa, path))
            t.daemon = True
            t.start()

    def generate_and_load(self, al, sp, pk, pa, path):
        # We will run a completely separate python process so we don't need to import generate_all_gifs.py dynamically
        import subprocess
        # Create a tiny generator script just for this request
        script = f"""
import sys, os
sys.path.append('{os.getcwd().replace(os.sep, "/")}')
import doc.generate_all_gifs as gen
kf = gen.generate_run('{al}', '{sp}', '{pk}', '{pa}')
frames = []
for x, y, deg, action in kf:
    frame = gen.base_img.copy()
    draw = gen.ImageDraw.Draw(frame)
    try: font = gen.ImageFont.truetype('arial.ttf', 20)
    except: font = gen.ImageFont.load_default()
    draw.rectangle([10, 10, gen.W-10, 120], fill='#0a0a0f', outline='#ffffff', width=2)
    draw.text((20, 15), f'Alliance: {al}', fill='#ff5252' if '{al}'=='RED' else '#42a5f5', font=font)
    draw.text((20, 40), f'Start Pos: {sp}', fill='#ffffff', font=font)
    draw.text((20, 65), f'Pickup Target: {pk}', fill='#00e676', font=font)
    draw.text((20, 90), f'Park Section: {pa}', fill='#ffd600', font=font)
    cx, cy = gen.f2c(x, y)
    r = 9.0 * gen.SCALE
    rad = gen.math.radians(deg)
    cos_h = gen.math.cos(rad)
    sin_h = gen.math.sin(rad)
    corners = [(-r, -r), (r, -r), (r, r), (-r, r)]
    rot_corners = []
    for cx_off, cy_off in corners:
        px = cx + cx_off * cos_h + cy_off * sin_h
        py = cy - (cx_off * sin_h - cy_off * cos_h)
        rot_corners.append((px, py))
    robot_color = '#ffffff' if '{al}'=='RED' else '#90caf9'
    if 'INTAKE' in action:
        draw.polygon(rot_corners, outline='#00e676', width=5)
        draw.text((cx-30, cy-40), 'INTAKE ON', fill='#00e676', font=font)
    else:
        draw.polygon(rot_corners, outline=robot_color, width=2)
    fx = cx + r * cos_h
    fy = cy - r * sin_h
    draw.line([(cx, cy), (fx, fy)], fill=robot_color, width=3)
    if 'SCOOP' in action:
        scoop_x = cx + (r + 7*gen.SCALE) * cos_h
        scoop_y = cy - (r + 7*gen.SCALE) * sin_h
        draw.line([(fx, fy), (scoop_x, scoop_y)], fill='#ffd600', width=8)
        draw.text((cx-30, cy-40), 'SCOOP DOWN', fill='#ffd600', font=font)
    if 'CAMERA' in action or 'SHOOT' in action:
        tx, ty = gen.f2c(72, 72)
        draw.line([(cx, cy), (tx, ty)], fill='#ff9800', width=2)
        if 'CAMERA' in action:
            draw.text((cx-30, cy-40), 'DETECTING...', fill='#ff9800', font=font)
        if 'SHOOT' in action:
            draw.text((cx-30, cy-40), 'SHOOTING!', fill='#00e676', font=font)
            progress = int(action.split('_')[1]) / 14.0
            proj_x = cx + (tx - cx) * progress
            proj_y = cy + (ty - cy) * progress
            draw.ellipse([proj_x-4, proj_y-4, proj_x+4, proj_y+4], fill='#00e676')
    frames.append(frame)
for _ in range(25):
    frames.append(frames[-1].copy())
frames[0].save(r'{path}', save_all=True, append_images=frames[1:], duration=70, loop=0)
"""
        with open('doc/temp_gen.py', 'w') as f:
            f.write(script)

        subprocess.run(['python', 'doc/temp_gen.py'])
        self.root.after(10, lambda: self.load_gif(path))

    def load_gif(self, path):
        self.frames = []
        try:
            gif = Image.open(path)
            while True:
                self.frames.append(ImageTk.PhotoImage(gif.copy()))
                gif.seek(len(self.frames))
        except Exception:
            pass

        if self.frames:
            self.frame_idx = 0
            self.play_anim()

    def play_anim(self):
        if not self.frames: return
        self.canvas.delete("all")
        self.canvas.create_image(400, 400, image=self.frames[self.frame_idx])
        self.frame_idx = (self.frame_idx + 1) % len(self.frames)
        self.anim_id = self.root.after(70, self.play_anim)

if __name__ == '__main__':
    root = tk.Tk()
    app = AutoShowcaseApp(root)
    root.mainloop()
