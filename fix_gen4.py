import re

with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

# Make sure all the old render_gif calls are gone, and ONLY the permutation matrix runs
run_block = """
if __name__ == '__main__':
    import os
    if not os.path.exists("doc/media"):
        os.makedirs("doc/media")

    for color in ["red", "blue"]:
        for start in ["std", "45", "opposite"]:
            # Park Only
            kf = gen_park_only(color, start)
            render_gif(kf, f"doc/media/{color}_{start}_park_only.gif", is_blue=(color=="blue"))

            # Standard (No Garden)
            kf = gen_full_auto(color, start, False)
            render_gif(kf, f"doc/media/{color}_{start}_standard.gif", is_blue=(color=="blue"))

            # Garden Pickup
            kf = gen_full_auto(color, start, True)
            render_gif(kf, f"doc/media/{color}_{start}_garden.gif", is_blue=(color=="blue"))

    print("Done! Rendered all permutations to doc/media/")
"""

idx = content.find("if __name__ == '__main__':")
if idx != -1:
    content = content[:idx] + run_block

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(content)
