with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

new_methods = """
# =============================================================================
# COMBINATORIAL ROUTINES FOR UNIVERSAL AUTO PREVIEWS
# =============================================================================

def gen_park_only(color, start_pos):
    kf = []
    if color == "red":
        if start_pos == "std":
            start = (63.0, 9.0, 90.0)
            end = (12.0, 94.0, 90.0)
        elif start_pos == "45":
            start = (39.0, 9.0, 90.0)
            end = (12.0, 94.0, 90.0)
        else:
            start = (63.0, 135.0, 270.0)
            end = (12.0, 124.0, 270.0)
    else:
        if start_pos == "std":
            start = (89.0, 135.0, 270.0)
            end = (132.0, 50.0, 270.0)
        elif start_pos == "45":
            start = (105.0, 135.0, 270.0)
            end = (132.0, 50.0, 270.0)
        else:
            start = (81.0, 9.0, 90.0)
            end = (132.0, 20.0, 90.0)

    for _ in range(8):
        kf.append((start[0], start[1], start[2], "START"))

    mid_x = 24.0 if color == "red" else 120.0
    mid1 = (mid_x, start[1], start[2])
    mid2 = (mid_x, end[1], start[2])

    kf.extend(lerp(start, mid1, 15, "DRIVE_X"))
    kf.extend(lerp(mid1, mid2, 20, "DRIVE_Y"))
    kf.extend(lerp(mid2, end, 15, "SLIDE_PARK"))

    for _ in range(15):
        kf.append((end[0], end[1], end[2], "PARK_HOLD"))

    return kf

def gen_full_auto(color, start_pos, garden_pickup):
    kf = []
    RED_STD, RED_45, RED_OPP = (63.0, 9.0, 90.0), (39.0, 9.0, 90.0), (63.0, 135.0, 270.0)
    RED_SHOOT_STD, RED_SHOOT_OPP = (63.0, 9.0, 90.0), (55.0, 128.0, 270.0)
    RED_CORNER = (10.5, 10.5, 270.0)
    RED_PARK, RED_PARK_OPP = (12.0, 94.0, 90.0), (12.0, 124.0, 270.0)

    BLUE_STD, BLUE_45, BLUE_OPP = (89.0, 135.0, 270.0), (105.0, 135.0, 270.0), (81.0, 9.0, 90.0)
    BLUE_SHOOT_STD, BLUE_SHOOT_OPP = (89.0, 135.0, 270.0), (89.0, 16.0, 90.0)
    BLUE_CORNER = (133.5, 133.5, 90.0)
    BLUE_PARK, BLUE_PARK_OPP = (132.0, 50.0, 270.0), (132.0, 20.0, 90.0)

    if color == "red":
        start = RED_STD if start_pos == "std" else RED_45 if start_pos == "45" else RED_OPP
        shoot1 = RED_SHOOT_STD if start_pos in ["std", "45"] else RED_SHOOT_OPP
        corner = RED_CORNER
        shoot2 = RED_SHOOT_OPP
        park = RED_PARK_OPP if start_pos == "opposite" else RED_PARK
        mid_x = 24.0
    else:
        start = BLUE_STD if start_pos == "std" else BLUE_45 if start_pos == "45" else BLUE_OPP
        shoot1 = BLUE_SHOOT_STD if start_pos in ["std", "45"] else BLUE_SHOOT_OPP
        corner = BLUE_CORNER
        shoot2 = BLUE_SHOOT_OPP
        park = BLUE_PARK_OPP if start_pos == "opposite" else BLUE_PARK
        mid_x = 120.0

    for _ in range(8):
        kf.append((start[0], start[1], start[2], "START"))

    if start_pos == "45":
        if color == "red":
            align = (39.0, 12.0, 65.0)
            kf.extend(lerp(start, align, 10, "ALIGN"))
            kf.extend(lerp(align, (24.0, align[1], 90.0), 10, "TO_CORRIDOR"))
            kf.extend(lerp((24.0, align[1], 90.0), (24.0, shoot1[1], 90.0), 10, "TO_Y"))
            kf.extend(lerp((24.0, shoot1[1], 90.0), shoot1, 15, "TO_SHOOT"))
        else:
            align = (105.0, 132.0, 245.0)
            kf.extend(lerp(start, align, 10, "ALIGN"))
            kf.extend(lerp(align, (120.0, align[1], 270.0), 10, "TO_CORRIDOR"))
            kf.extend(lerp((120.0, align[1], 270.0), (120.0, shoot1[1], 270.0), 10, "TO_Y"))
            kf.extend(lerp((120.0, shoot1[1], 270.0), shoot1, 15, "TO_SHOOT"))
    elif start_pos == "opposite":
        if color == "red":
            kf.extend(lerp(start, (start[0], 128.0, 270.0), 10, "BYPASS"))
            kf.extend(lerp((start[0], 128.0, 270.0), shoot1, 10, "TO_SHOOT"))
        else:
            kf.extend(lerp(start, (start[0], 16.0, 90.0), 10, "BYPASS"))
            kf.extend(lerp((start[0], 16.0, 90.0), shoot1, 10, "TO_SHOOT"))

    for i in range(25):
        kf.append((shoot1[0], shoot1[1], shoot1[2], f"SHOOT_1_{i}"))

    if garden_pickup:
        if color == "red":
            kf.extend(lerp(shoot1, (14.0, shoot1[1], 270.0), 12, "TO_T7"))
            kf.extend(lerp((14.0, shoot1[1], 270.0), (14.0, 36.0, 270.0), 15, "DRIVE_SOUTH"))
            kf.extend(lerp((14.0, 36.0, 270.0), corner, 12, "GLIDE_CORNER"))
            for i in range(16):
                kf.append((corner[0], corner[1], corner[2], f"INTAKE_{i}"))
            kf.extend(lerp(corner, (14.0, 36.0, 270.0), 12, "PULL_OUT"))
            kf.extend(lerp((14.0, 36.0, 270.0), (14.0, shoot2[1], 270.0), 22, "DRIVE_NORTH"))
            kf.extend(lerp((14.0, shoot2[1], 270.0), shoot2, 14, "TO_SHOOT2"))
        else:
            kf.extend(lerp(shoot1, (130.0, shoot1[1], 90.0), 12, "TO_T12"))
            kf.extend(lerp((130.0, shoot1[1], 90.0), (130.0, 108.0, 90.0), 15, "DRIVE_NORTH"))
            kf.extend(lerp((130.0, 108.0, 90.0), corner, 12, "GLIDE_CORNER"))
            for i in range(16):
                kf.append((corner[0], corner[1], corner[2], f"INTAKE_{i}"))
            kf.extend(lerp(corner, (130.0, 108.0, 90.0), 12, "PULL_OUT"))
            kf.extend(lerp((130.0, 108.0, 90.0), (130.0, shoot2[1], 90.0), 22, "DRIVE_SOUTH"))
            kf.extend(lerp((130.0, shoot2[1], 90.0), shoot2, 14, "TO_SHOOT2"))

        for i in range(25):
            kf.append((shoot2[0], shoot2[1], shoot2[2], f"SHOOT_2_{i}"))

        kf.extend(lerp(shoot2, (mid_x, shoot2[1], shoot2[2]), 12, "TO_CORRIDOR"))
        kf.extend(lerp((mid_x, shoot2[1], shoot2[2]), (mid_x, park[1], shoot2[2]), 15, "TO_PARK_Y"))
        kf.extend(lerp((mid_x, park[1], shoot2[2]), park, 12, "SLIDE_PARK"))
    else:
        kf.extend(lerp(shoot1, (mid_x, shoot1[1], shoot1[2]), 12, "TO_CORRIDOR"))
        kf.extend(lerp((mid_x, shoot1[1], shoot1[2]), (mid_x, park[1], shoot1[2]), 15, "TO_PARK_Y"))
        kf.extend(lerp((mid_x, park[1], shoot1[2]), park, 12, "SLIDE_PARK"))

    for _ in range(15):
        kf.append((park[0], park[1], park[2], "PARK_HOLD"))

    return kf
"""

# Replace all the individual routine generators with our combinatorial generator
import re

content = re.sub(
    r"# 1\. Red Standard:.*?return keyframes\s+",
    new_methods + "\n",
    content,
    flags=re.DOTALL
)

main_exec = """
if __name__ == '__main__':
    import os
    if not os.path.exists("doc/media"):
        os.makedirs("doc/media")

    for color in ["red", "blue"]:
        for start in ["std", "45", "opposite"]:
            render_gif(gen_park_only(color, start), f"doc/media/{color}_{start}_park_only.gif", is_blue=(color=="blue"))
            render_gif(gen_full_auto(color, start, False), f"doc/media/{color}_{start}_standard.gif", is_blue=(color=="blue"))
            render_gif(gen_full_auto(color, start, True), f"doc/media/{color}_{start}_garden.gif", is_blue=(color=="blue"))

    print("Done! Rendered all permutations to doc/media/")
"""

content = re.sub(r"if __name__ == '__main__':.*", main_exec, content, flags=re.DOTALL)

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(content)
