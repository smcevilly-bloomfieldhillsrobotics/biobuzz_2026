
import sys, os
sys.path.append('C:/Users/smcev/StudioProjects/Quickstart')
import doc.generate_all_gifs as gen
kf = gen.generate_run('RED', 'RED_GARDEN_3_TILES', 'GARDEN', 'BOTTOM_HALF')
frames = []
for x, y, deg, action in kf:
    frame = gen.base_img.copy()
    draw = gen.ImageDraw.Draw(frame)
    try: font = gen.ImageFont.truetype('arial.ttf', 20)
    except: font = gen.ImageFont.load_default()
    draw.rectangle([10, 10, gen.W-10, 120], fill='#0a0a0f', outline='#ffffff', width=2)
    draw.text((20, 15), f'Alliance: RED', fill='#ff5252' if 'RED'=='RED' else '#42a5f5', font=font)
    draw.text((20, 40), f'Start Pos: RED_GARDEN_3_TILES', fill='#ffffff', font=font)
    draw.text((20, 65), f'Pickup Target: GARDEN', fill='#00e676', font=font)
    draw.text((20, 90), f'Park Section: BOTTOM_HALF', fill='#ffd600', font=font)
    cx, cy = gen.f2c(x, y)
    r = 9.0 * gen.SCALE
    rad = gen.math.radians(deg)
    cos_h = gen.math.cos(rad)
    sin_h = gen.math.sin(rad)
    corners = [(-r, -r), (r, -r), (r, r), (-r, r)]
    rot_corners = []
    for cx_off, cy_off in corners:
        px = cx + cx_off * cos_h + cy_off * sin_h
        py = cy - (cx_off * sin_h - cy_off * cos_h)
        rot_corners.append((px, py))
    robot_color = '#ffffff' if 'RED'=='RED' else '#90caf9'
    if 'INTAKE' in action:
        draw.polygon(rot_corners, outline='#00e676', width=5)
        draw.text((cx-30, cy-40), 'INTAKE ON', fill='#00e676', font=font)
    else:
        draw.polygon(rot_corners, outline=robot_color, width=2)
    fx = cx + r * cos_h
    fy = cy - r * sin_h
    draw.line([(cx, cy), (fx, fy)], fill=robot_color, width=3)
    if 'SCOOP' in action:
        scoop_x = cx + (r + 7*gen.SCALE) * cos_h
        scoop_y = cy - (r + 7*gen.SCALE) * sin_h
        draw.line([(fx, fy), (scoop_x, scoop_y)], fill='#ffd600', width=8)
        draw.text((cx-30, cy-40), 'SCOOP DOWN', fill='#ffd600', font=font)
    if 'CAMERA' in action or 'SHOOT' in action:
        tx, ty = gen.f2c(72, 72)
        draw.line([(cx, cy), (tx, ty)], fill='#ff9800', width=2)
        if 'CAMERA' in action:
            draw.text((cx-30, cy-40), 'DETECTING...', fill='#ff9800', font=font)
        if 'SHOOT' in action:
            draw.text((cx-30, cy-40), 'SHOOTING!', fill='#00e676', font=font)
            progress = int(action.split('_')[1]) / 14.0
            proj_x = cx + (tx - cx) * progress
            proj_y = cy + (ty - cy) * progress
            draw.ellipse([proj_x-4, proj_y-4, proj_x+4, proj_y+4], fill='#00e676')
    frames.append(frame)
for _ in range(25):
    frames.append(frames[-1].copy())
frames[0].save(r'C:\Users\smcev\StudioProjects\Quickstart\doc\gifs\RED_RED_GARDEN_3_TILES_GARDEN_BOTTOM_HALF.gif', save_all=True, append_images=frames[1:], duration=70, loop=0)
