import re

with open('generator_script.py', 'r', encoding='utf-8') as f:
    content = f.read()

# Fix the 45 bypass rotation proximity
new_logic = """    if start_pos == "45":
        if color == "red":
            pull = (39.0, 19.0, 90.0) # Move forward > 10" from wall before rotating
            align = (39.0, 19.0, 65.0)
            kf.extend(viz.lerp(start, pull, 10, "DRIVE_CLEARANCE"))
            kf.extend(viz.lerp(pull, align, 10, "ALIGN"))
            kf.extend(viz.lerp(align, shoot1, 15, "TO_SHOOT"))
        else:
            pull = (105.0, 125.0, 270.0) # Move forward > 10" from wall before rotating
            align = (105.0, 125.0, 245.0)
            kf.extend(viz.lerp(start, pull, 10, "DRIVE_CLEARANCE"))
            kf.extend(viz.lerp(pull, align, 10, "ALIGN"))
            kf.extend(viz.lerp(align, shoot1, 15, "TO_SHOOT"))
    elif start_pos == "opposite":"""

content = re.sub(
    r'    if start_pos == "45":.*?    elif start_pos == "opposite":',
    new_logic,
    content,
    flags=re.DOTALL
)

with open('generator_script.py', 'w', encoding='utf-8') as f:
    f.write(content)