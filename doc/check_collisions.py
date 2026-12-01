import math
import csv

def check_collisions():
    flowers = [
        (46.8, 140.5, 3.5, "Flower 1 (Top)"),
        (140.5, 94.8, 3.5, "Flower 2 (Right)"),
        (94.5, 3.5, 3.5, "Flower 3 (Bottom)"),
        (3.5, 47.0, 3.5, "Flower 4 (Left)")
    ]

    filename = "doc/auto_trace_debug.csv"

    def line_circle(x1, y1, x2, y2, cx, cy, r):
        ac_x = cx - x1; ac_y = cy - y1
        ab_x = x2 - x1; ab_y = y2 - y1
        ab_len = math.hypot(ab_x, ab_y)
        if ab_len == 0: return False
        proj = (ac_x * ab_x + ac_y * ab_y) / ab_len
        if proj < 0: proj = 0
        if proj > ab_len: proj = ab_len
        closest_x = x1 + proj * (ab_x / ab_len)
        closest_y = y1 + proj * (ab_y / ab_len)
        return math.hypot(cx - closest_x, cy - closest_y) <= r

    has_collision = False

    try:
        with open(filename, 'r') as file:
            reader = csv.reader(file)
            next(reader) # skip header

            for row in reader:
                frame = row[0]
                action = row[1]
                cx, cy = float(row[2]), float(row[3])
                pts = [float(x) for x in row[5:]]

                poly = [(pts[0], pts[1]), (pts[2], pts[3]), (pts[4], pts[5]), (pts[6], pts[7])]

                for fx, fy, fr, fname in flowers:
                    # Quick distance check to optimize
                    if math.hypot(cx - fx, cy - fy) < 18.0:
                        for i in range(4):
                            x1, y1 = poly[i]; x2, y2 = poly[(i+1)%4]
                            if line_circle(x1, y1, x2, y2, fx, fy, fr):
                                print(f"COLLISION DETECTED at Frame {frame} ({action}) - Robot at ({cx:.2f}, {cy:.2f}, {float(row[4]):.2f}°) hits {fname}")
                                has_collision = True
    except FileNotFoundError:
        print(f"Error: {filename} not found. Please run interactive_auto.py and click 'Export Trace (Debug)' first.")
        return

    if not has_collision:
        print("Trace is 100% SAFE. No collisions detected with any flowers.")

if __name__ == "__main__":
    check_collisions()
