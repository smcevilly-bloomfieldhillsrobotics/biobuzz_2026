import math
from PIL import Image, ImageDraw

WIDTH = 900
HEIGHT = 500

# Canvas showing both Option 1 (Bottom Half) and Option 2 (Top Half) side-by-side
im = Image.new("RGB", (WIDTH, HEIGHT), "#1e2029")
draw = ImageDraw.Draw(im)

def draw_t25_box(draw, offset_x, offset_y, size, is_bottom_half, title):
    scale = size / 24.0

    # Outer Tile 25
    x1, y1 = offset_x, offset_y
    x2, y2 = offset_x + size, offset_y + size
    draw.rectangle([x1, y1, x2, y2], fill="#282b36", outline="#60667a", width=2)

    # Y halfway line (Y = 108")
    y_half = offset_y + (size / 2.0)
    draw.line([x1, y_half, x2, y_half], fill="#ffca28", width=2)

    # Draw horizontal park rectangle (24" wide x 12" high)
    if is_bottom_half:
        # Bottom half: Y: 96" to 108"
        rx1, ry1 = x1, y_half
        rx2, ry2 = x2, y2
        draw.rectangle([rx1, ry1, rx2, ry2], fill="#4a151b", outline="#e53935", width=3)
        draw.text((rx1 + 25, ry1 + 35), "RED PARK ZONE\nBottom Half (Y: 96\" to 108\")\nCenter: (X=12\", Y=102\")", fill="#ff8a80")
        draw.text((x1 + 30, offset_y + 35), "Top Half: (Y: 108\" to 120\")\n[Field / Driving Area]", fill="#757575")
    else:
        # Top half: Y: 108" to 120"
        rx1, ry1 = x1, offset_y
        rx2, ry2 = x2, y_half
        draw.rectangle([rx1, ry1, rx2, ry2], fill="#4a151b", outline="#e53935", width=3)
        draw.text((rx1 + 25, ry1 + 35), "RED PARK ZONE\nTop Half (Y: 108\" to 120\")\nCenter: (X=12\", Y=114\")", fill="#ff8a80")
        draw.text((x1 + 30, y_half + 35), "Bottom Half: (Y: 96\" to 108\")\n[Field / Driving Area]", fill="#757575")

    # Titles
    draw.text((offset_x, offset_y - 30), title, fill="#ffffff")
    draw.text((offset_x + 5, y_half - 16), "Y = 108\" (Halfway)", fill="#ffca28")

draw_t25_box(draw, 50, 70, 360, is_bottom_half=True, title="OPTION A: Bottom Half (Y: 96\" to 108\")")
draw_t25_box(draw, 480, 70, 360, is_bottom_half=False, title="OPTION B: Top Half (Y: 108\" to 120\")")

draw.text((50, HEIGHT - 35), "Left Wall: X = 0\"   |   Right Seam: X = 24\"   |   Full Width along X: 24\"", fill="#81d4fa")

output_path = "C:/Users/smcev/StudioProjects/Quickstart/tile25_park_preview.png"
im.save(output_path)
print(f"Comparison saved to: {output_path}")
