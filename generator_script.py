import visualize_auto as viz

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
            start = (81.0, 135.0, 270.0)
            end = (132.0, 50.0, 270.0)
        elif start_pos == "45":
            start = (105.0, 135.0, 270.0)
            end = (132.0, 50.0, 270.0)
        else:
            start = (81.0, 9.0, 90.0)
            end = (132.0, 20.0, 90.0)

    for _ in range(8):
        kf.append((start[0], start[1], start[2], "START"))

    if start_pos == "opposite":
        # Bypass flower by moving Y first
        if color == "red":
            mid0 = (start[0], 128.0, start[2])
            mid1 = (36.0, 128.0, start[2])
            mid2 = (36.0, end[1], start[2])
        else:
            mid0 = (start[0], 16.0, start[2])
            mid1 = (108.0, 16.0, start[2])
            mid2 = (108.0, end[1], start[2])

        kf.extend(viz.lerp(start, mid0, 10, "BYPASS_FLOWER_Y"))
        kf.extend(viz.lerp(mid0, mid1, 15, "BYPASS_FLOWER_X"))
        kf.extend(viz.lerp(mid1, mid2, 15, "DRIVE_Y"))
        kf.extend(viz.lerp(mid2, (end[0], end[1], start[2]), 15, "SLIDE_PARK"))
    else:
        mid_x = 36.0 if color == "red" else 108.0
        if start_pos == "45":
            # Pull off wall safely before X move
            if color == "red":
                pull = (start[0], 19.0, start[2])
            else:
                pull = (start[0], 125.0, start[2])
            kf.extend(viz.lerp(start, pull, 10, "PULL_OFF_WALL"))
            mid1 = (mid_x, pull[1], start[2])
            kf.extend(viz.lerp(pull, mid1, 15, "DRIVE_X"))
        else:
            mid1 = (mid_x, start[1], start[2])
            kf.extend(viz.lerp(start, mid1, 15, "DRIVE_X"))

        mid2 = (mid_x, end[1], start[2])
        kf.extend(viz.lerp(mid1, mid2, 20, "DRIVE_Y"))
        kf.extend(viz.lerp(mid2, (end[0], end[1], start[2]), 15, "SLIDE_PARK"))

    for _ in range(15):
        kf.append((end[0], end[1], start[2], "PARK_HOLD"))

    return kf

def gen_full_auto(color, start_pos, garden_pickup):
    kf = []
    RED_STD, RED_45, RED_OPP = (63.0, 9.0, 90.0), (39.0, 9.0, 90.0), (63.0, 135.0, 270.0)
    RED_SHOOT_STD, RED_SHOOT_OPP = (63.0, 9.0, 90.0), (55.0, 128.0, 270.0)
    RED_CORNER = (10.5, 10.5, 270.0)
    RED_PARK, RED_PARK_OPP = (12.0, 94.0, 90.0), (12.0, 124.0, 270.0)

    BLUE_STD, BLUE_45, BLUE_OPP = (81.0, 135.0, 270.0), (105.0, 135.0, 270.0), (81.0, 9.0, 90.0)
    BLUE_SHOOT_STD, BLUE_SHOOT_OPP = (81.0, 135.0, 270.0), (81.0, 16.0, 90.0)
    BLUE_CORNER = (133.5, 133.5, 90.0)
    BLUE_PARK, BLUE_PARK_OPP = (132.0, 50.0, 270.0), (132.0, 20.0, 90.0)

    if color == "red":
        start = RED_STD if start_pos == "std" else RED_45 if start_pos == "45" else RED_OPP
        shoot1 = RED_SHOOT_STD if start_pos in ["std", "45"] else RED_SHOOT_OPP
        corner = RED_CORNER
        shoot2 = RED_SHOOT_OPP
        park = RED_PARK_OPP if start_pos == "opposite" else RED_PARK
        mid_x = 36.0
    else:
        start = BLUE_STD if start_pos == "std" else BLUE_45 if start_pos == "45" else BLUE_OPP
        shoot1 = BLUE_SHOOT_STD if start_pos in ["std", "45"] else BLUE_SHOOT_OPP
        corner = BLUE_CORNER
        shoot2 = BLUE_SHOOT_OPP
        park = BLUE_PARK_OPP if start_pos == "opposite" else BLUE_PARK
        mid_x = 108.0

    for _ in range(8):
        kf.append((start[0], start[1], start[2], "START"))

    if start_pos == "45":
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
    elif start_pos == "opposite":
        if color == "red":
            kf.extend(viz.lerp(start, (start[0], 128.0, 270.0), 10, "BYPASS_FLOWER"))
            kf.extend(viz.lerp((start[0], 128.0, 270.0), shoot1, 10, "TO_SHOOT"))
        else:
            kf.extend(viz.lerp(start, (start[0], 16.0, 90.0), 10, "BYPASS_FLOWER"))
            kf.extend(viz.lerp((start[0], 16.0, 90.0), shoot1, 10, "TO_SHOOT"))

    for i in range(25):
        kf.append((shoot1[0], shoot1[1], shoot1[2], f"SHOOT_1_{i}"))

    final_heading = shoot1[2]

    if garden_pickup:
        if color == "red":
            kf.extend(viz.lerp(shoot1, (shoot1[0], 36.0, 90.0), 10, "DRIVE_UP"))
            kf.extend(viz.lerp((shoot1[0], 36.0, 90.0), (36.0, 36.0, 270.0), 15, "STRAFE_TURN_WEST"))
            kf.extend(viz.lerp((36.0, 36.0, 270.0), corner, 15, "GLIDE_CORNER"))
            for i in range(16):
                kf.append((corner[0], corner[1], corner[2], f"INTAKE_{i}"))
            kf.extend(viz.lerp(corner, (36.0, 36.0, 270.0), 12, "PULL_OUT"))
            kf.extend(viz.lerp((36.0, 36.0, 270.0), (36.0, 96.0, 270.0), 22, "DRIVE_NORTH_T26"))
            kf.extend(viz.lerp((36.0, 96.0, 270.0), (36.0, shoot2[1], 270.0), 10, "DRIVE_NORTH_SHOOT"))
            kf.extend(viz.lerp((36.0, shoot2[1], 270.0), shoot2, 15, "STRAFE_EAST"))
        else:
            kf.extend(viz.lerp(shoot1, (shoot1[0], 108.0, 270.0), 10, "DRIVE_DOWN"))
            kf.extend(viz.lerp((shoot1[0], 108.0, 270.0), (108.0, 108.0, 90.0), 15, "STRAFE_TURN_EAST"))
            kf.extend(viz.lerp((108.0, 108.0, 90.0), corner, 15, "GLIDE_CORNER"))
            for i in range(16):
                kf.append((corner[0], corner[1], corner[2], f"INTAKE_{i}"))
            kf.extend(viz.lerp(corner, (108.0, 108.0, 90.0), 12, "PULL_OUT"))
            kf.extend(viz.lerp((108.0, 108.0, 90.0), (108.0, 48.0, 90.0), 22, "DRIVE_SOUTH_T11"))
            kf.extend(viz.lerp((108.0, 48.0, 90.0), (108.0, shoot2[1], 90.0), 10, "DRIVE_SOUTH_SHOOT"))
            kf.extend(viz.lerp((108.0, shoot2[1], 90.0), shoot2, 15, "STRAFE_WEST"))

        for i in range(25):
            kf.append((shoot2[0], shoot2[1], shoot2[2], f"SHOOT_2_{i}"))

        final_heading = shoot2[2]
        kf.extend(viz.lerp(shoot2, (mid_x, shoot2[1], final_heading), 12, "TO_CORRIDOR"))
        kf.extend(viz.lerp((mid_x, shoot2[1], final_heading), (mid_x, park[1], final_heading), 15, "TO_PARK_Y"))
        kf.extend(viz.lerp((mid_x, park[1], final_heading), (park[0], park[1], final_heading), 12, "SLIDE_PARK"))
    else:
        final_heading = shoot1[2]
        kf.extend(viz.lerp(shoot1, (mid_x, shoot1[1], final_heading), 12, "TO_CORRIDOR"))
        kf.extend(viz.lerp((mid_x, shoot1[1], final_heading), (mid_x, park[1], final_heading), 15, "TO_PARK_Y"))
        kf.extend(viz.lerp((mid_x, park[1], final_heading), (park[0], park[1], final_heading), 12, "SLIDE_PARK"))

    for _ in range(15):
        kf.append((park[0], park[1], final_heading, "PARK_HOLD"))

    return kf

if __name__ == '__main__':
    for color in ["red", "blue"]:
        for start in ["std", "45", "opposite"]:
            r_color = "#d32f2f" if color == "red" else "#1976d2"
            b_color = "#ff7043" if color == "red" else "#42a5f5"
            viz.render_gif(gen_park_only(color, start), f"doc/media/{color}_{start}_park_only.gif", f"{color.upper()} {start.upper()} Park Only", r_color, b_color)
            viz.render_gif(gen_full_auto(color, start, False), f"doc/media/{color}_{start}_standard.gif", f"{color.upper()} {start.upper()} Standard", r_color, b_color)
            if start != "opposite":
                viz.render_gif(gen_full_auto(color, start, True), f"doc/media/{color}_{start}_garden.gif", f"{color.upper()} {start.upper()} Garden Pickup", r_color, b_color)
    print("Done! Rendered all permutations to doc/media/")