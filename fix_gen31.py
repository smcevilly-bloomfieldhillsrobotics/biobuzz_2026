import re

with open('generator_script.py', 'r', encoding='utf-8') as f:
    content = f.read()

# Fix the missing indentation for the 45 degree bypass chunk
broken = """        if start_pos == "45":
        if color == "red":"""

fixed = """        if start_pos == "45":
            if color == "red":"""

content = content.replace(broken, fixed)

with open('generator_script.py', 'w', encoding='utf-8') as f:
    f.write(content)
