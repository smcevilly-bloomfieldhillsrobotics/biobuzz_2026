import re

with open('generator_script.py', 'r', encoding='utf-8') as f:
    content = f.read()

# Update Red rendering logic from X/Y 24 to 36
content = content.replace("mid_x = 24.0 if color == \"red\" else 120.0", "mid_x = 36.0 if color == \"red\" else 108.0")

# Re-route garden explicitly for center 36 and 108
content = content.replace("kf.extend(viz.lerp((shoot1[0], 24.0, 90.0), (24.0, 24.0, 270.0), 15, \"STRAFE_TURN_WEST\"))", "kf.extend(viz.lerp((shoot1[0], 36.0, 90.0), (36.0, 36.0, 270.0), 15, \"STRAFE_TURN_WEST\"))")
content = content.replace("kf.extend(viz.lerp((shoot1[0], 24.0, 90.0), (24.0, 24.0, 270.0)", "kf.extend(viz.lerp((shoot1[0], 36.0, 90.0), (36.0, 36.0, 270.0)")
content = content.replace("kf.extend(viz.lerp((24.0, 24.0, 270.0), corner, 15, \"GLIDE_CORNER\"))", "kf.extend(viz.lerp((36.0, 36.0, 270.0), corner, 15, \"GLIDE_CORNER\"))")
content = content.replace("kf.extend(viz.lerp(corner, (24.0, 24.0, 270.0), 12, \"PULL_OUT\"))", "kf.extend(viz.lerp(corner, (36.0, 36.0, 270.0), 12, \"PULL_OUT\"))")
content = content.replace("kf.extend(viz.lerp((24.0, 24.0, 270.0), (24.0, shoot2[1], 270.0), 22, \"DRIVE_NORTH\"))", "kf.extend(viz.lerp((36.0, 36.0, 270.0), (36.0, shoot2[1], 270.0), 22, \"DRIVE_NORTH\"))")
content = content.replace("kf.extend(viz.lerp((24.0, shoot2[1], 270.0), shoot2, 15, \"STRAFE_EAST\"))", "kf.extend(viz.lerp((36.0, shoot2[1], 270.0), shoot2, 15, \"STRAFE_EAST\"))")
content = content.replace("mid1 = (24.0, 128.0, start[2])", "mid1 = (36.0, 128.0, start[2])")
content = content.replace("mid2 = (24.0, end[1], start[2])", "mid2 = (36.0, end[1], start[2])")
content = content.replace("(shoot1[0], 24.0, 90.0)", "(shoot1[0], 36.0, 90.0)")

# Update Blue
content = content.replace("kf.extend(viz.lerp((shoot1[0], 120.0, 270.0), (120.0, 120.0, 90.0), 15, \"STRAFE_TURN_EAST\"))", "kf.extend(viz.lerp((shoot1[0], 108.0, 270.0), (108.0, 108.0, 90.0), 15, \"STRAFE_TURN_EAST\"))")
content = content.replace("kf.extend(viz.lerp((120.0, 120.0, 90.0), corner, 15, \"GLIDE_CORNER\"))", "kf.extend(viz.lerp((108.0, 108.0, 90.0), corner, 15, \"GLIDE_CORNER\"))")
content = content.replace("kf.extend(viz.lerp(corner, (120.0, 120.0, 90.0), 12, \"PULL_OUT\"))", "kf.extend(viz.lerp(corner, (108.0, 108.0, 90.0), 12, \"PULL_OUT\"))")
content = content.replace("kf.extend(viz.lerp((120.0, 120.0, 90.0), (120.0, shoot2[1], 90.0), 22, \"DRIVE_SOUTH\"))", "kf.extend(viz.lerp((108.0, 108.0, 90.0), (108.0, shoot2[1], 90.0), 22, \"DRIVE_SOUTH\"))")
content = content.replace("kf.extend(viz.lerp((120.0, shoot2[1], 90.0), shoot2, 15, \"STRAFE_WEST\"))", "kf.extend(viz.lerp((108.0, shoot2[1], 90.0), shoot2, 15, \"STRAFE_WEST\"))")
content = content.replace("mid1 = (120.0, 16.0, start[2])", "mid1 = (108.0, 16.0, start[2])")
content = content.replace("mid2 = (120.0, end[1], start[2])", "mid2 = (108.0, end[1], start[2])")
content = content.replace("(shoot1[0], 120.0, 270.0)", "(shoot1[0], 108.0, 270.0)")

with open('generator_script.py', 'w', encoding='utf-8') as f:
    f.write(content)
