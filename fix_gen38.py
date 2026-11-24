with open('generator_script.py', 'r', encoding='utf-8') as f:
    content = f.read()

# I found that the generator for the "garden pickup" path has red 45 doing an incorrect return trajectory.
import re

content = content.replace('kf.extend(viz.lerp((24.0, 24.0, 270.0), (24.0, shoot2[1], 270.0), 22, "DRIVE_NORTH"))',
                          'kf.extend(viz.lerp((36.0, 36.0, 270.0), (36.0, 96.0, 270.0), 22, "DRIVE_NORTH_T26"))\n            kf.extend(viz.lerp((36.0, 96.0, 270.0), (36.0, shoot2[1], 270.0), 10, "DRIVE_NORTH_SHOOT"))')

content = content.replace('kf.extend(viz.lerp((36.0, 36.0, 270.0), (36.0, shoot2[1], 270.0), 22, "DRIVE_NORTH"))',
                          'kf.extend(viz.lerp((36.0, 36.0, 270.0), (36.0, 96.0, 270.0), 22, "DRIVE_NORTH_T26"))\n            kf.extend(viz.lerp((36.0, 96.0, 270.0), (36.0, shoot2[1], 270.0), 10, "DRIVE_NORTH_SHOOT"))')

# Same idea for Blue (crossing 48.0 instead of 96.0)
content = content.replace('kf.extend(viz.lerp((108.0, 108.0, 90.0), (108.0, shoot2[1], 90.0), 22, "DRIVE_SOUTH"))',
                          'kf.extend(viz.lerp((108.0, 108.0, 90.0), (108.0, 48.0, 90.0), 22, "DRIVE_SOUTH_T11"))\n            kf.extend(viz.lerp((108.0, 48.0, 90.0), (108.0, shoot2[1], 90.0), 10, "DRIVE_SOUTH_SHOOT"))')

with open('generator_script.py', 'w', encoding='utf-8') as f:
    f.write(content)
