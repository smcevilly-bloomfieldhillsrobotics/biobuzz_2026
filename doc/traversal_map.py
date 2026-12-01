import math
import os
from PIL import Image, ImageDraw, ImageFont

W, H = 800, 800
MARGIN = 60
FIELD_SIZE = W - 2 * MARGIN
SCALE = FIELD_SIZE / 144.0

def f2c(x, y):
    return MARGIN + x * SCALE, H - MARGIN - y * SCALE

# Robot dimensions in inches
ROBOT_WIDTH = 17.5
ROBOT_LENGTH = 17.0

def draw_field():
    img = Image.new('RGB', (W, H), '#14151e')
    draw = ImageDraw.Draw(img)
    tile_px = 24.0 * SCALE

    # Draw field grid
    for i in range(7):
        x = MARGIN + i * tile_px
        y = (H - MARGIN) - i * tile_px
        draw.line([(x, MARGIN), (x, H - MARGIN)], fill='#232635', width=1)
        draw.line([(MARGIN, y), (MARGIN + FIELD_SIZE, y)], fill='#232635', width=1)

    # Draw field borders
    draw.rectangle([MARGIN, (H - MARGIN) - FIELD_SIZE, MARGIN + FIELD_SIZE, H - MARGIN], outline='#555b78', width=2)

    # Draw parking zones
    draw.rectangle([f2c(0, 120)[0], f2c(0, 120)[1], f2c(24, 96)[0], f2c(24, 96)[1]], fill='#381414', outline='#ef5350', width=2)
    draw.rectangle([f2c(120, 48)[0], f2c(120, 48)[1], f2c(144, 24)[0], f2c(144, 24)[1]], fill='#10223d', outline='#42a5f5', width=2)

    # Draw center stage
    draw.rectangle([f2c(60, 84)[0], f2c(60, 84)[1], f2c(84, 60)[0], f2c(84, 60)[1]], fill='#2e260a', outline='#ffd600', width=2)

    def draw_flower(cx_f, cy_f, col):
        r = 3.5 * SCALE; cx, cy = f2c(cx_f, cy_f)
        draw.ellipse([cx-r, cy-r, cx+r, cy+r], fill=col)

    draw_flower(3.5, 47.0, '#ff5252')
    draw_flower(94.5, 3.5, '#42a5f5')
    draw_flower(140.5, 94.8, '#42a5f5')
    draw_flower(46.8, 140.5, '#ff5252')

    def draw_garden_balls(gx, gy):
        for ox, oy in [(-3,-3), (3,-3), (-3,3), (3,3)]:
            cx, cy = f2c(gx+ox, gy+oy); r = 1.75*SCALE
            draw.ellipse([cx-r, cy-r, cx+r, cy+r], fill='#ffee58')

    draw_garden_balls(10.5, 10.5)
    draw_garden_balls(133.5, 133.5)

    return img, draw

def draw_transparent_robot(draw, img_with_alpha, cx_in, cy_in, heading_deg, color_hex):
    # Convert hex to RGBA with ~30% opacity (0x4D)
    fill_color = color_hex + '4D'
    outline_color = color_hex + 'B3' # ~70% opacity for outline

    cx, cy = f2c(cx_in, cy_in)

    # Calculate corner points in field coordinates (inches) relative to center
    half_w = ROBOT_WIDTH / 2.0
    half_l = ROBOT_LENGTH / 2.0

    # Robot corners: FL, FR, BR, BL
    corners_in = [
        (half_l, -half_w),  # Front Left
        (half_l, half_w),   # Front Right
        (-half_l, half_w),  # Back Right
        (-half_l, -half_w)  # Back Left
    ]

    rad = math.radians(heading_deg)
    cos_h = math.cos(rad)
    sin_h = math.sin(rad)

    # Rotate and translate corners, then convert to canvas coordinates
    rotated_corners = []
    for dx, dy in corners_in:
        # Rotate
        rot_dx = dx * cos_h - dy * sin_h
        rot_dy = dx * sin_h + dy * cos_h
        # Translate and map to canvas
        px, py = f2c(cx_in + rot_dx, cy_in + rot_dy)
        rotated_corners.append((px, py))

    # Draw polygon on the alpha image
    alpha_draw = ImageDraw.Draw(img_with_alpha)
    alpha_draw.polygon(rotated_corners, fill=fill_color, outline=outline_color, width=2)

    # Draw front indicator line
    front_cx, front_cy = f2c(cx_in + (half_l * cos_h), cy_in + (half_l * sin_h))
    alpha_draw.line([(cx, cy), (front_cx, front_cy)], fill=outline_color, width=2)

def draw_traversal_route(draw, x_in, color):
    # Draw dashed line for the traversal route
    top_x, top_y = f2c(x_in, 144)
    bot_x, bot_y = f2c(x_in, 0)

    # Create dashed line effect
    dash_len = 10
    total_len = math.hypot(bot_x - top_x, bot_y - top_y)
    num_dashes = int(total_len / (dash_len * 2))

    for i in range(num_dashes):
        start_y = top_y + (bot_y - top_y) * (i * 2) / (num_dashes * 2)
        end_y = top_y + (bot_y - top_y) * (i * 2 + 1) / (num_dashes * 2)
        draw.line([(top_x, start_y), (bot_x, end_y)], fill=color, width=2)

def generate_map():
    img, draw = draw_field()

    # Create an overlay image with alpha channel for transparent shapes
    overlay = Image.new('RGBA', img.size, (255, 255, 255, 0))

    # === RED ALLIANCE (Left Side) ===
    # 1. Red Safe Corridor (X=36.0)
    draw_traversal_route(draw, 36.0, '#ff5252')
    # Label corridor
    tx, ty = f2c(36, 138)
    draw.text((tx+10, ty), "Red Corridor (X=36.0)", fill='#ff5252')

    # Draw Red Robots at key points along corridor
    draw_transparent_robot(draw, overlay, 36.0, 36.0, 270, '#ff5252') # Turning to origin corner
    draw_transparent_robot(draw, overlay, 36.0, 120.0, 90, '#ff5252') # Passing midway

    # === BLUE ALLIANCE (Right Side) ===
    # 2. Blue Safe Corridor (X=108.0)
    draw_traversal_route(draw, 108.0, '#42a5f5')
    # Label corridor
    tx, ty = f2c(108, 138)
    draw.text((tx-140, ty), "Blue Corridor (X=108.0)", fill='#42a5f5')

    # Draw Blue Robots at key points along corridor
    draw_transparent_robot(draw, overlay, 108.0, 108.0, 90, '#42a5f5') # Turning to blue corner
    draw_transparent_robot(draw, overlay, 108.0, 24.0, 270, '#42a5f5') # Passing midway

    # === CENTER TRAVERSAL (X=72.0) ===
    # 3. Center Line
    draw_traversal_route(draw, 72.0, '#ffd600')
    tx, ty = f2c(72, 138)
    draw.text((tx+10, ty), "Center Route (X=72.0)", fill='#ffd600')

    # Draw Yellow Robots
    draw_transparent_robot(draw, overlay, 72.0, 72.0, 90, '#ffd600') # Dead center

    # === SHOOTING POSITIONS (To show alignment) ===
    # Red Start/Shoot straight
    draw_transparent_robot(draw, overlay, 63.0, 14.0, 90, '#ff1744')
    # Red Angled Shoot
    draw_transparent_robot(draw, overlay, 32.75, 24.0, 55.5, '#ff1744')

    # Blue Start/Shoot straight
    draw_transparent_robot(draw, overlay, 81.0, 135.0, 270, '#2979ff')
    # Blue Angled Shoot
    draw_transparent_robot(draw, overlay, 111.25, 120.0, 235.5, '#2979ff')

    # Composite the overlay onto the base image
    img = Image.alpha_composite(img.convert('RGBA'), overlay).convert('RGB')

    os.makedirs('C:/Users/smcev/StudioProjects/Quickstart/.artifacts/dcb3606a-b328-45fa-bafa-9c60d443d0cf', exist_ok=True)
    img.save('C:/Users/smcev/StudioProjects/Quickstart/.artifacts/dcb3606a-b328-45fa-bafa-9c60d443d0cf/traversal_map.png')

if __name__ == '__main__':
    generate_map()
