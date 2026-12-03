poses = {
    'startPose': (56.0, 8.5),
    'shootingPositionPose': (56.0, 36.0),
    'altStartPose': (32.75, 8.5),
    'altIntermediateTarget': (32.75, 24.0),
    'aprilTagStartPose': (63.0, 135.5),
    'aprilTagIntermediatePose': (36.0, 130.0),
    'aprilTagFinalPose': (63.0, 130.0),
    'redParkBottomHalfPose': (14.75, 102.0),
    'redParkTopHalfPose': (14.75, 114.0),
    'blueParkBottomHalfPose': (129.25, 30.0),
    'blueParkTopHalfPose': (129.25, 42.0),
    'redTopAltStartPose': (32.75, 135.5),
    'redTopStdStartPose': (63.0, 135.5),
    'redOppositeShootPose': (63.0, 130.0),
    'originCornerPose': (10.5, 10.5),
    'flower1ApproachPose': (46.8, 119.5),
    'flower1ScoopPose': (46.8, 134.0),
    'flower2ApproachPose': (119.5, 94.8),
    'flower2ScoopPose': (134.0, 94.8),
    'flower3ApproachPose': (94.5, 33.0),
    'flower3ScoopPose': (94.5, 12.90),
    'flower4ApproachPose': (33.0, 47.0),
    'flower4ScoopPose': (12.90, 47.0),
    'altIntermediatePose': (36.0, 120.0),
    'blueAltStartPose': (111.25, 135.5),
    'blueAltIntermediateTarget': (111.25, 125.0),
    'blueAprilTagStartPose': (81.0, 135.5),
    'blueAprilTagIntermediatePose': (108.0, 14.0),
    'blueAprilTagFinalPose': (81.0, 14.0),
    'blueOppositeShootPose': (81.0, 14.0),
    'blueSimpleStartPose': (120.0, 8.5),
    'blueTopStdStartPose': (81.0, 8.5),
    'blueTopAltStartPose': (111.25, 8.5),
    'blueAltIntermediatePose': (108.0, 24.0),
    'parkStartPose': (63.0, 8.5),
    'parkPose1': (36.0, 14.0),
    'parkPose2': (36.0, 102.0)
}

width, height = 800, 800
scale = width / 144.0

svg = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{width}" height="{height}" style="background-color: white; font-family: sans-serif;">']

# Draw grid (24 inch tiles)
for i in range(0, 145, 24):
    pos = i * scale
    svg.append(f'<line x1="{pos}" y1="0" x2="{pos}" y2="{height}" stroke="#e0e0e0" stroke-width="2" />')
    svg.append(f'<line x1="0" y1="{pos}" x2="{width}" y2="{pos}" stroke="#e0e0e0" stroke-width="2" />')

# Draw border
svg.append(f'<rect x="0" y="0" width="{width}" height="{height}" fill="none" stroke="black" stroke-width="4" />')

# Draw poses
for name, (x, y) in poses.items():
    if "blue" in name.lower():
        color = "blue"
    elif "red" in name.lower():
        color = "red"
    elif "flower" in name.lower():
        color = "green"
    else:
        color = "black"

    svg_x = x * scale
    svg_y = height - (y * scale) # Invert Y axis so 0,0 is bottom left

    svg.append(f'<circle cx="{svg_x}" cy="{svg_y}" r="4" fill="{color}" />')
    # Add text background for readability
    svg.append(f'<text x="{svg_x + 6}" y="{svg_y + 4}" font-size="10" fill="{color}">{name}</text>')

svg.append("</svg>")

with open("C:/Users/smcev/StudioProjects/Quickstart/.artifacts/22a69ba2-32a7-423c-bac0-6994521dc391/poses.svg", "w") as out:
    out.write("\n".join(svg))
print("SVG generated successfully.")
