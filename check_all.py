import math

flowers = [
    (46.8, 140.5, 3.5, "Flower 1 (Top)"),
    (140.5, 94.8, 3.5, "Flower 2 (Right)"),
    (94.5, 3.5, 3.5, "Flower 3 (Bottom)"),
    (3.5, 47.0, 3.5, "Flower 4 (Left)")
]

def check_pose(px, py, heading):
    hw = 17.5 / 2.0
    hl = 17.0 / 2.0
    robot_radius = math.hypot(hw, hl)

    for fx, fy, fr, fname in flowers:
        if math.hypot(px - fx, py - fy) < (robot_radius + fr):
            rad = math.radians(heading)
            cos_h, sin_h = math.cos(rad), math.sin(rad)
            pts = []
            for dx, dy in [(hl, -hw), (hl, hw), (-hl, hw), (-hl, -hw)]:
                pts.append((px + dx * cos_h - dy * sin_h, py + dx * sin_h + dy * cos_h))

            def line_circle(x1, y1, x2, y2, cx, cy, r):
                ac_x = cx - x1; ac_y = cy - y1
                ab_x = x2 - x1; ab_y = y2 - y1
                ab_len = math.hypot(ab_x, ab_y)
                if ab_len == 0: return math.hypot(cx - x1, cy - y1) <= r
                proj = (ac_x * ab_x + ac_y * ab_y) / ab_len
                if proj < 0: proj = 0
                if proj > ab_len: proj = ab_len
                closest_x = x1 + proj * (ab_x / ab_len)
                closest_y = y1 + proj * (ab_y / ab_len)
                return math.hypot(cx - closest_x, cy - closest_y) <= r

            for j in range(4):
                if line_circle(pts[j][0], pts[j][1], pts[(j+1)%4][0], pts[(j+1)%4][1], fx, fy, fr):
                    return fname
    return None

def check_path(desc, p1, p2, is_linear=False):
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
        if hit:
            print(f"COLLISION: {desc} hits {hit} at ({x:.1f}, {y:.1f}, {h:.1f}°)")
            return True
    return False

def test_garden_return():
    # originCornerToShootPaths logic from PedroPaths.kt
    # RED
    corner = (10.5, 10.5, 270.0)
    # Red Audience Straight (Dog leg applies)
    target = (63.0, 14.0, 90.0)
    p1 = (42.75, 36.0, 270.0)
    p2 = (42.75, 30.0, 270.0)
    p3 = (target[0], 30.0, 270.0)

    print("--- RED GARDEN -> AUDIENCE STRAIGHT ---")
    check_path("Corner to P1", corner, p1)
    check_path("P1 to SafeY", p1, p2)
    check_path("SafeY to P3", p2, p3)
    check_path("P3 to Target (Linear turn)", p3, target, is_linear=True)

    # Red Far Side Straight
    target = (63.0, 130.0, 270.0)
    p2 = (42.75, 114.0, 270.0)
    p3 = (target[0], 114.0, 270.0)
    print("--- RED GARDEN -> FAR STRAIGHT ---")
    check_path("Corner to P1", corner, p1)
    check_path("P1 to SafeY", p1, p2)
    check_path("SafeY to P3", p2, p3)
    check_path("P3 to Target (Linear turn)", p3, target, is_linear=True)

def test_garden_approach():
    # shootToOriginCornerPaths logic from PedroPaths.kt
    print("--- RED FAR STRAIGHT -> GARDEN ---")
    start = (63.0, 130.0, 270.0)
    p1 = (start[0], 36.0, 90.0)
    p2 = (42.75, 36.0, 270.0)
    corner = (10.5, 10.5, 270.0)
    check_path("Start to P1", start, p1, is_linear=True)
    check_path("P1 to P2", p1, p2, is_linear=True)
    check_path("P2 to Corner", p2, corner)

    print("--- RED FAR ANGLED -> GARDEN ---")
    start = (32.75, 120.0, 304.5)
    p1 = (start[0], 36.0, 90.0)
    p2 = (42.75, 36.0, 270.0)
    check_path("Start to P1", start, p1, is_linear=True)
    check_path("P1 to P2", p1, p2, is_linear=True)
    check_path("P2 to Corner", p2, corner)

    print("--- RED AUDIENCE ANGLED -> GARDEN ---")
    start = (32.75, 24.0, 55.5)
    p1 = (start[0], 36.0, 90.0)
    p2 = (42.75, 36.0, 270.0)
    corner = (10.5, 10.5, 270.0)
    check_path("Start to P1", start, p1, is_linear=True)
    check_path("P1 to P2", p1, p2, is_linear=True)
    check_path("P2 to Corner", p2, corner)

def run_full_permutation():
    # Helper to simulate ALL UniversalAutoOpMode.kt path generation logic
    pass # Wait, let's just write an exact port of generateSegment and check ALL permutations

test_garden_return()
test_garden_approach()
