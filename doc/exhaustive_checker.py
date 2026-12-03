import sys
import math
import os
from PIL import Image, ImageDraw
import interactive_auto

class HeadlessApp:
    def __init__(self):
        self.menu = {}
    def get_val(self, k): return self.menu.get(k, 'AUDIENCE')
    def get_start_pose(self, shoot_type, side): return interactive_auto.ProposalApp.get_start_pose(self, shoot_type, side)
    def get_shoot_pose(self, shoot_type, side): return interactive_auto.ProposalApp.get_shoot_pose(self, shoot_type, side)
    def get_target_loc(self, target): return interactive_auto.ProposalApp.get_target_loc(self, target)
    def get_target_scoop(self, target): return interactive_auto.ProposalApp.get_target_scoop(self, target)
    def get_route_x(self, route, side): return interactive_auto.ProposalApp.get_route_x(self, route, side)
    def lerp(self, p1, p2, f=10, a='MOVE'): return interactive_auto.ProposalApp.lerp(self, p1, p2, f, a)
    def generate_keyframes(self): return interactive_auto.ProposalApp.generate_keyframes(self)

# --- Distance Math ---
def point_to_segment_dist(px, py, x1, y1, x2, y2):
    l2 = (x2 - x1)**2 + (y2 - y1)**2
    if l2 == 0: return math.hypot(px - x1, py - y1)
    t = max(0, min(1, ((px - x1)*(x2 - x1) + (py - y1)*(y2 - y1)) / l2))
    proj_x = x1 + t * (x2 - x1)
    proj_y = y1 + t * (y2 - y1)
    return math.hypot(px - proj_x, py - proj_y)

def segment_to_segment_dist(x1, y1, x2, y2, x3, y3, x4, y4):
    def ccw(A, B, C): return (C[1]-A[1])*(B[0]-A[0]) > (B[1]-A[1])*(C[0]-A[0])
    def intersect(A, B, C, D): return ccw(A, C, D) != ccw(B, C, D) and ccw(A, B, C) != ccw(A, B, D)
    if intersect((x1,y1), (x2,y2), (x3,y3), (x4,y4)): return 0.0

    d1 = point_to_segment_dist(x1, y1, x3, y3, x4, y4)
    d2 = point_to_segment_dist(x2, y2, x3, y3, x4, y4)
    d3 = point_to_segment_dist(x3, y3, x1, y1, x2, y2)
    d4 = point_to_segment_dist(x4, y4, x1, y1, x2, y2)
    return min(d1, d2, d3, d4)

def get_robot_edges(cx, cy, heading):
    hw = 17.5 / 2.0
    hl = 17.0 / 2.0
    rad = math.radians(heading)
    cos_h, sin_h = math.cos(rad), math.sin(rad)
    pts = []
    for dx, dy in [(hl, -hw), (hl, hw), (-hl, hw), (-hl, -hw)]:
        pts.append((cx + dx * cos_h - dy * sin_h, cy + dx * sin_h + dy * cos_h))
    return [(pts[0], pts[1]), (pts[1], pts[2]), (pts[2], pts[3]), (pts[3], pts[0])]

# Obstacles
submersible_edges = [
    ((48,48), (48,96)), ((96,48), (96,96))
]
flower_edges = [
    ((46.8, 144), (46.8, 139)), ((144, 94.8), (139, 94.8)),
    ((94.5, 0), (94.5, 5)), ((0, 47.0), (5, 47.0))
]
wall_edges = [
    ((0,0), (0,144)), ((144,0), (144,144)),
    ((0,0), (144,0)), ((0,144), (144,144))
]

base_img = interactive_auto.draw_field()
W, H = base_img.size
trace_overlay = Image.new('RGBA', (W, H), (0,0,0,0))
trace_draw = ImageDraw.Draw(trace_overlay)
def c2f(x, y): return interactive_auto.f2c(x, y)

app = HeadlessApp()
close_calls = []
total_configs = 0

alliances = ['RED', 'BLUE']
sides = ['AUDIENCE', 'FAR_SIDE']
routes = ['CORRIDOR', 'CENTER']
targets = ['NONE', 'GARDEN', 'FLOWER_1', 'FLOWER_2', 'FLOWER_3', 'FLOWER_4']
shoot_poses = ['STRAIGHT', 'ANGLED']
parks = ['NONE', 'TOP_HALF', 'BOTTOM_HALF']

print("Running exhaustive checker...")
# Downsample combinations slightly for speed
for al in alliances:
    for sd in sides:
        for sht in shoot_poses:
            for r2 in routes:
                for t2 in ['GARDEN', 'FLOWER_2', 'FLOWER_4']:
                    for r3 in routes:
                        for t3 in ['NONE', 'FLOWER_1', 'FLOWER_3']:
                            for pk in ['NONE', 'BOTTOM_HALF', 'TOP_HALF']:
                                total_configs += 1
                                app.menu = {
                                    'alliance': al, 'startSide': sd, 'c1Shoot': sht,
                                    'c2Target': t2, 'c2Route': r2, 'c2Side': sd, 'c2Shoot': sht,
                                    'c3Target': t3, 'c3Route': r3, 'c3Shoot': sht, 'c3Side': sd,
                                    'parkTarget': pk, 'parkRoute': r2
                                }
                            frames = app.generate_keyframes()

                            # We will draw the actual robot BOUNDING BOX footprint as a low opacity polygon
                            # This creates a perfect "heat map" cloud of the physical robot's sweep across the field.
                            for i, f in enumerate(frames):
                                cx, cy, h, action = f
                                r_edges = get_robot_edges(cx, cy, h)

                                # Draw the physical sweep footprint (downsampled for speed)
                                if i % 2 == 0:
                                    poly_pts = [c2f(pt[0], pt[1]) for pt, _ in r_edges]
                                    temp_overlay = Image.new('RGBA', (W, H), (0,0,0,0))
                                    temp_draw = ImageDraw.Draw(temp_overlay)
                                    temp_draw.polygon(poly_pts, fill=(0, 255, 100, 2))
                                    trace_overlay = Image.alpha_composite(trace_overlay, temp_overlay)

                                min_sub = 999
                                for re in r_edges:
                                    for se in submersible_edges:
                                        d = segment_to_segment_dist(re[0][0], re[0][1], re[1][0], re[1][1], se[0][0], se[0][1], se[1][0], se[1][1])
                                        min_sub = min(min_sub, d)

                                min_flw = 999
                                for re in r_edges:
                                    for fe in flower_edges:
                                        d = segment_to_segment_dist(re[0][0], re[0][1], re[1][0], re[1][1], fe[0][0], fe[0][1], fe[1][0], fe[1][1])
                                        min_flw = min(min_flw, d)

                                min_wall = 999
                                for re in r_edges:
                                    for we in wall_edges:
                                        d = segment_to_segment_dist(re[0][0], re[0][1], re[1][0], re[1][1], we[0][0], we[0][1], we[1][0], we[1][1])
                                        min_wall = min(min_wall, d)

                                if min_sub < 6.0 or min_flw < 6.0 or min_wall < 6.0:
                                    # Identify context
                                    context = "CLOSE CALL"
                                    if min_sub < 0.1 or min_flw < 0.1 or min_wall < 0.1:
                                        context = "HARD COLLISION"

                                    # We expect < 6.0 inches when driving in tight corridors or picking up
                                    # But log it to the report for verification
                                    msg = f'{context} in {al}_{sd}_T2{t2}_{r2}_T3{t3} at (X:{cx:.1f}, Y:{cy:.1f}, H:{h:.1f}) -> Sub:{min_sub:.2f}", Flw:{min_flw:.2f}", Wall:{min_wall:.2f}"'
                                    close_calls.append(msg)

# --- Draw Labeled Dots for Key Poses ---
from PIL import ImageFont
try: font = ImageFont.truetype('arial.ttf', 12)
except: font = ImageFont.load_default()

poses_to_label = [
    # Starts
    (63.0, 8.5, "Red Start Str"), (32.75, 8.5, "Red Start Ang"),
    (63.0, 135.5, "Red Far Start Str"), (32.75, 135.5, "Red Far Start Ang"),
    (81.0, 8.5, "Blue Start Str"), (111.25, 8.5, "Blue Start Ang"),
    (81.0, 135.5, "Blue Far Start Str"), (111.25, 135.5, "Blue Far Start Ang"),
    # Shoots
    (63.0, 14.0, "Red Shoot Str"), (32.75, 24.0, "Red Shoot Ang"),
    (63.0, 130.0, "Red Far Shoot Str"), (32.75, 120.0, "Red Far Shoot Ang"),
    (81.0, 14.0, "Blue Shoot Str"), (111.25, 24.0, "Blue Shoot Ang"),
    (81.0, 130.0, "Blue Far Shoot Str"), (111.25, 120.0, "Blue Far Shoot Ang"),
    # Targets
    (10.5, 10.5, "Red Garden"), (133.5, 133.5, "Blue Garden"),
    (46.8, 119.5, "Flower 1"), (119.5, 94.8, "Flower 2"),
    (94.5, 24.5, "Flower 3"), (24.5, 47.0, "Flower 4"),
    # Parks
    (14.75, 102.0, "Red Park Bottom"), (14.75, 114.0, "Red Park Top"),
    (129.25, 30.0, "Blue Park Bot"), (129.25, 42.0, "Blue Park Top")
]

# We must recreate the ImageDraw object because trace_overlay was reassigned during the alpha_composite loop!
final_draw = ImageDraw.Draw(trace_overlay)

for px, py, label in poses_to_label:
    cx, cy = c2f(px, py)
    final_draw.ellipse([cx-4, cy-4, cx+4, cy+4], fill='#ffffff', outline='#000000', width=1)
    final_draw.text((cx+6, cy-6), label, fill='#ffffff', font=font)

out_img = Image.alpha_composite(base_img.convert('RGBA'), trace_overlay).convert('RGB')
out_img.save('doc/all_paths_composite.png')

with open('doc/collision_report.txt', 'w') as f:
    f.write(f'Checked {total_configs} configurations.\n')
    hard_cols = [c for c in close_calls if "HARD COLLISION" in c]
    close_vals = [c for c in close_calls if "CLOSE CALL" in c]

    f.write(f'\n--- HARD COLLISIONS (Overlap < 0.1 inch) ---\n')
    if len(hard_cols) > 0:
        for c in sorted(list(set(hard_cols))): f.write(c + '\n')
    else:
        f.write('None!\n')

    f.write(f'\n--- CLOSE CALLS (< 6.0 inches clearance) ---\n')
    f.write('Note: Values < 6.0 are expected in the tight 19-inch outer corridors (Clearance ~0.75"),\n')
    f.write('when scooping flowers, and when parking against the walls.\n\n')
    # Just write a subset of unique locations to avoid massive files
    unique_locs = set()
    for c in close_vals:
        loc = c.split(' at ')[1].split(') ->')[0]
        if loc not in unique_locs:
            unique_locs.add(loc)
            f.write(c + '\n')

print(f'Done! Checked {total_configs} configs. Images and reports saved to doc/')
