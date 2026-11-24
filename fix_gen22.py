import re

with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

new_garden_logic = """
    if garden_pickup:
        if color == "red":
            kf.extend(lerp(shoot1, (shoot1[0], shoot1[1] + 24.0, 90.0), 10, "DRIVE_UP"))
            kf.extend(lerp((shoot1[0], shoot1[1] + 24.0, 90.0), (shoot1[0], shoot1[1] + 24.0, 270.0), 8, "TURN_GARDEN"))
            kf.extend(lerp((shoot1[0], shoot1[1] + 24.0, 270.0), (shoot1[0], 12.0, 270.0), 15, "DRIVE_TO_12_X"))
            kf.extend(lerp((shoot1[0], 12.0, 270.0), (12.0, 12.0, 270.0), 15, "DRIVE_TO_12_Y"))
            kf.extend(lerp((12.0, 12.0, 270.0), corner, 12, "GLIDE_CORNER"))
            for i in range(16):
                kf.append((corner[0], corner[1], corner[2], f"INTAKE_{i}"))
            kf.extend(lerp(corner, (12.0, 12.0, 270.0), 12, "PULL_OUT"))
            kf.extend(lerp((12.0, 12.0, 270.0), (shoot2[0], 12.0, 270.0), 15, "RETURN_X"))
            kf.extend(lerp((shoot2[0], 12.0, 270.0), shoot2, 22, "RETURN_Y"))
        else:
            kf.extend(lerp(shoot1, (shoot1[0], shoot1[1] - 24.0, 270.0), 10, "DRIVE_UP"))
            kf.extend(lerp((shoot1[0], shoot1[1] - 24.0, 270.0), (shoot1[0], shoot1[1] - 24.0, 90.0), 8, "TURN_GARDEN"))
            kf.extend(lerp((shoot1[0], shoot1[1] - 24.0, 90.0), (shoot1[0], 132.0, 90.0), 15, "DRIVE_TO_132_X"))
            kf.extend(lerp((shoot1[0], 132.0, 90.0), (132.0, 132.0, 90.0), 15, "DRIVE_TO_132_Y"))
            kf.extend(lerp((132.0, 132.0, 90.0), corner, 12, "GLIDE_CORNER"))
            for i in range(16):
                kf.append((corner[0], corner[1], corner[2], f"INTAKE_{i}"))
            kf.extend(lerp(corner, (132.0, 132.0, 90.0), 12, "PULL_OUT"))
            kf.extend(lerp((132.0, 132.0, 90.0), (shoot2[0], 132.0, 90.0), 15, "RETURN_X"))
            kf.extend(lerp((shoot2[0], 132.0, 90.0), shoot2, 22, "RETURN_Y"))

        for i in range(25):
"""

content = re.sub(
    r'    if garden_pickup:.*?for i in range\(25\):',
    new_garden_logic.strip("\n"),
    content,
    flags=re.DOTALL
)

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(content)
