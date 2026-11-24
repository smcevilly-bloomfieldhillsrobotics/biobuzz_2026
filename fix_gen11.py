import re

with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

# Add a check to drop garden pickup if it's the opposite side
new_full_auto = """
def gen_full_auto(color, start_pos, garden_pickup):
    if start_pos == "opposite":
        garden_pickup = False

    kf = []
"""

content = content.replace("def gen_full_auto(color, start_pos, garden_pickup):\n    kf = []", new_full_auto)

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(content)
