import re

with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

render_override = """
    for color in ["red", "blue"]:
        for start in ["std", "45", "opposite"]:
            render_gif(gen_park_only(color, start), f"doc/media/{color}_{start}_park_only.gif", f"{color.upper()} {start.upper()} Park Only")
            render_gif(gen_full_auto(color, start, False), f"doc/media/{color}_{start}_standard.gif", f"{color.upper()} {start.upper()} Standard")
            if start != "opposite":
                render_gif(gen_full_auto(color, start, True), f"doc/media/{color}_{start}_garden.gif", f"{color.upper()} {start.upper()} Garden Pickup")
"""

content = re.sub(
    r'    for color in \["red", "blue"\]:.*?render_gif\(gen_full_auto\(color, start, True\), f"doc/media/\{color\}_\{start\}_garden\.gif", "Garden Pickup"\)',
    render_override,
    content,
    flags=re.DOTALL
)

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(content)
