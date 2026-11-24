import re

with open('generator_script.py', 'r', encoding='utf-8') as f:
    content = f.read()

# I missed the mid_x parameter updates in the gen_full_auto section!
content = content.replace("mid_x = 24.0", "mid_x = 36.0")
content = content.replace("mid_x = 120.0", "mid_x = 108.0")

with open('generator_script.py', 'w', encoding='utf-8') as f:
    f.write(content)