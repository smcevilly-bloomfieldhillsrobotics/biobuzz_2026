import math

flowers = [
    (46.8, 140.5, 3.5, "Flower 1 (Top)"),
    (140.5, 94.8, 3.5, "Flower 2 (Right)"),
    (94.5, 3.5, 3.5, "Flower 3 (Bottom)"),
    (3.5, 47.0, 3.5, "Flower 4 (Left)")
]

def check_pose(px, py, heading):
    hw, hl = 17.5/2.0, 17.0/2.0
    robot_radius = math.hypot(hw, hl)
    for fx, fy, fr, fname in flowers:
        if math.hypot(px - fx, py - fy) < (robot_radius + fr):
            rad = math.radians(heading)
            cos_h, sin_h = math.cos(rad), math.sin(rad)
            pts = [(px + dx*cos_h - dy*sin_h, py + dx*sin_h + dy*cos_h) for dx,dy in [(hl,-hw),(hl,hw),(-hl,hw),(-hl,-hw)]]
            def line_circle(x1,y1,x2,y2,cx,cy,r):
                ac_x, ac_y = cx - x1, cy - y1
                ab_x, ab_y = x2 - x1, y2 - y1
                ab_len = math.hypot(ab_x, ab_y)
                if ab_len == 0: return math.hypot(cx - x1, cy - y1) <= r
                proj = max(0, min(ab_len, (ac_x * ab_x + ac_y * ab_y) / ab_len))
                closest_x, closest_y = x1 + proj * (ab_x / ab_len), y1 + proj * (ab_y / ab_len)
                return math.hypot(cx - closest_x, cy - closest_y) <= r
            for j in range(4):
                if line_circle(pts[j][0], pts[j][1], pts[(j+1)%4][0], pts[(j+1)%4][1], fx, fy, fr):
                    return fname
    return None

def check_path(p1, p2, is_linear=False):
    x1, y1, h1 = p1
    x2, y2, h2 = p2
    if is_linear:
        diff = h2 - h1
        while diff > 180: diff -= 360
        while diff < -180: diff += 360
        h2 = h1 + diff
    steps = 100
    for i in range(steps):
        t = i / float(steps - 1)
        x = x1 + (x2 - x1) * t
        y = y1 + (y2 - y1) * t
        h = h1 if not is_linear else (h1 + (h2 - h1) * t)
        hit = check_pose(x, y, h)
        if hit: return hit
    return None

# Kotlin logic reimplementation
def get_shoot_pose(is_blue, is_aud, is_straight):
    if not is_blue:
        if is_aud: return (63.0, 24.0, 90.0) if is_straight else (32.75, 24.0, 55.5)
        else: return (63.0, 120.0, 270.0) if is_straight else (32.75, 120.0, 304.5)
    else:
        if is_aud: return (81.0, 24.0, 90.0) if is_straight else (111.25, 24.0, 124.5)
        else: return (89.0, 120.0, 270.0) if is_straight else (111.25, 120.0, 235.5)

def generate_segment(frm, route, to, is_blue):
    rx = 72.0 if route == 'CENTER' else (42.75 if not is_blue else 101.25)
    sh, th = frm[2], to[2]

    sfy = 30.0 if frm[1] < 30.0 else (114.0 if frm[1] > 114.0 else frm[1])
    sty = 30.0 if to[1] < 30.0 else (114.0 if to[1] > 114.0 else to[1])

    segments = []
    curr = frm

    if abs(curr[1] - sfy) > 1.0:
        p = (curr[0], sfy, sh)
        segments.append((curr, p, False))
        curr = p

    if abs(curr[0] - rx) > 1.0:
        p = (rx, curr[1], sh)
        segments.append((curr, p, False))
        curr = p

    if abs(curr[1] - sty) > 1.0:
        p = (rx, sty, th)
        segments.append((curr, p, abs(sh - th) > 1e-3))
        curr = p

    if abs(curr[0] - to[0]) > 1.0:
        p = (to[0], curr[1], th)
        segments.append((curr, p, False))
        curr = p

    if abs(curr[1] - to[1]) > 1.0:
        segments.append((curr, to, False))

    return segments

def test_garden_corner_to_shoot(is_blue, is_aud, is_straight):
    # Same logic as PedroPaths originCornerToShootPaths
    target = get_shoot_pose(is_blue, is_aud, is_straight)
    sy = 30.0 if target[1] < 30.0 else (114.0 if target[1] > 114.0 else target[1])
    if not is_blue:
        p1 = (42.75, 36.0, 270.0)
        p2 = (42.75, sy, 270.0)
        p3 = (target[0], sy, 270.0)

        hit1 = check_path((10.5,10.5,270.0), p1, False)
        hit2 = check_path(p1, p2, False)
        hit3 = check_path(p2, p3, False)
        hit4 = check_path(p3, target, True)
    else:
        p1 = (101.25, 108.0, 90.0)
        p2 = (101.25, sy, 90.0)
        p3 = (target[0], sy, 90.0)

        hit1 = check_path((133.5,133.5,90.0), p1, False)
        hit2 = check_path(p1, p2, False)
        hit3 = check_path(p2, p3, False)
        hit4 = check_path(p3, target, True)
    return hit1 or hit2 or hit3 or hit4

total = 0
collisions = 0
for is_blue in [False, True]:
    for route in ['CORRIDOR', 'CENTER']:
        for frm_aud in [True, False]:
            for frm_str in [True, False]:
                for to_aud in [True, False]:
                    for to_str in [True, False]:
                        frm = get_shoot_pose(is_blue, frm_aud, frm_str)
                        to = get_shoot_pose(is_blue, to_aud, to_str)
                        segs = generate_segment(frm, route, to, is_blue)
                        for p1, p2, is_lin in segs:
                            hit = check_path(p1, p2, is_lin)
                            if hit:
                                print(f"[{'BLUE' if is_blue else 'RED'} {route}] {frm} -> {to} | HITS {hit}!")
                                collisions += 1
                                break
                        total += 1

print(f"General Segment Checks: {collisions} collisions out of {total} routes.")

gc_total = 0
gc_col = 0
for is_blue in [False, True]:
    for is_aud in [True, False]:
        for is_str in [True, False]:
            hit = test_garden_corner_to_shoot(is_blue, is_aud, is_str)
            if hit:
                print(f"[{'BLUE' if is_blue else 'RED'} GARDEN RETURN to {'AUD' if is_aud else 'FAR'} {'STR' if is_str else 'ANG'}] | HITS {hit}!")
                gc_col += 1
            gc_total += 1
print(f"Garden Return Checks: {gc_col} collisions out of {gc_total} routes.")
