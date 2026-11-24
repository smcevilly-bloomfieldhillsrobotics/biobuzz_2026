import re

with open('generator_script.py', 'r', encoding='utf-8') as f:
    content = f.read()

replacement = """for start in ["std", "45", "opposite"]:
            viz.render_gif(gen_park_only(color, start), f"doc/media/{color}_{start}_park_only.gif", f"{color.upper()} {start.upper()} Park Only", r_color, b_color)
            viz.render_gif(gen_full_auto(color, start, False), f"doc/media/{color}_{start}_standard.gif", f"{color.upper()} {start.upper()} Standard", r_color, b_color)
            if start != "opposite":
                viz.render_gif(gen_full_auto(color, start, True), f"doc/media/{color}_{start}_garden.gif", f"{color.upper()} {start.upper()} Garden Pickup", r_color, b_color)
"""

content = re.sub(
    r'for start in \["std", "45", "opposite"\]:.*?render_gif\(gen_full_auto\(color, start, True\), f"doc/media/\{color\}_\{start\}_garden\.gif", f"\{color\.upper\(\)\} \{start\.upper\(\)\} Garden Pickup", r_color, b_color\)',
    replacement,
    content,
    flags=re.DOTALL
)

with open('generator_script.py', 'w', encoding='utf-8') as f:
    f.write(content)