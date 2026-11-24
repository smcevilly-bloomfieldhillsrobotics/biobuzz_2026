import re

with open('generator_script.py', 'r', encoding='utf-8') as f:
    content = f.read()

# Fix the 45-degree bypass routing
new_logic = """    if start_pos == "45":
        if color == "red":
            align = (39.0, 12.0, 65.0)
            kf.extend(viz.lerp(start, align, 10, "ALIGN"))
            kf.extend(viz.lerp(align, shoot1, 15, "TO_SHOOT"))
        else:
            align = (105.0, 132.0, 245.0)
            kf.extend(viz.lerp(start, align, 10, "ALIGN"))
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