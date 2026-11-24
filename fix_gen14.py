import re

with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

run_block = """
def main():
    import os
    if not os.path.exists("doc/media"):
        os.makedirs("doc/media")

    for color in ["red", "blue"]:
        for start in ["std", "45", "opposite"]:
            r_color = "#d32f2f" if color == "red" else "#1976d2"
            b_color = "#ff7043" if color == "red" else "#42a5f5"
            render_gif(gen_park_only(color, start), f"doc/media/{color}_{start}_park_only.gif", f"{color.upper()} {start.upper()} Park Only", r_color, b_color)
            render_gif(gen_full_auto(color, start, False), f"doc/media/{color}_{start}_standard.gif", f"{color.upper()} {start.upper()} Standard", r_color, b_color)
            if start != "opposite":
                render_gif(gen_full_auto(color, start, True), f"doc/media/{color}_{start}_garden.gif", f"{color.upper()} {start.upper()} Garden Pickup", r_color, b_color)

    print("Done! Rendered all permutations to doc/media/")
"""

content = re.sub(r'def main\(\):.*', run_block + "\nif __name__ == '__main__':\n    main()", content, flags=re.DOTALL)

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(content)
