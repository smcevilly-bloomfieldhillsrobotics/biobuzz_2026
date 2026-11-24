import re
with open('generator_script.py', 'r', encoding='utf-8') as f:
    lines = f.readlines()

for i in range(47, 52):
    lines[i] = "    " + lines[i]

with open('generator_script.py', 'w', encoding='utf-8') as f:
    f.writelines(lines)