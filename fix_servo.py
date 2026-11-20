import re

with open('auto_generator_visual_gui.py', 'r', encoding='utf-8') as f:
    content = f.read()

anim_build_logic = """            for step in range(steps):
                t = step / float(steps)
                x = w1["x"] + dx * t
                y = w1["y"] + dy * t
                h = w1["heading"] + dh * t

                # Default arm to whatever action it has, handling basic state tracking
                arm_down = False
                w1_action = w1.get("action", "")
                w2_action = w2.get("action", "")
                if "Servo down" in w1_action or "Servo down" in w2_action:
                    arm_down = True
                if "Servo up" in w1_action or "Servo up" in w2_action:
                    arm_down = False

                self.anim_frames.append((x, y, h, arm_down, i+2, False, 0))

            # Pause at waypoint
            action = w2.get("action", "")
            arm_down = "Servo down" in action
            if "Servo up" in action:
                arm_down = False

            if "Shoot" in action or "feed" in action:
                # Add shooting animation frames (balls flying)
                for f in range(25):
                    self.anim_frames.append((w2["x"], w2["y"], w2["heading"], arm_down, i+2, True, f/25.0))
            else:
                for _ in range(15):
                    self.anim_frames.append((w2["x"], w2["y"], w2["heading"], arm_down, i+2, False, 0))"""

content = re.sub(
    r'            for step in range\(steps\):.*?self\.anim_frames\.append\(\(w2\["x"\], w2\["y"\], w2\["heading"\], "Servo down" in action, i\+2, False, 0\)\)',
    anim_build_logic,
    content,
    flags=re.DOTALL
)

with open('auto_generator_visual_gui.py', 'w', encoding='utf-8') as f:
    f.write(content)
