import re

with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

main_exec = """
def main():
    pass

if __name__ == '__main__':
    import os
    if not os.path.exists("doc/media"):
        os.makedirs("doc/media")

    for color in ["red", "blue"]:
        for start in ["std", "45", "opposite"]:
            render_gif(gen_park_only(color, start), f"doc/media/{color}_{start}_park_only.gif", is_blue=(color=="blue"))
            render_gif(gen_full_auto(color, start, False), f"doc/media/{color}_{start}_standard.gif", is_blue=(color=="blue"))
            render_gif(gen_full_auto(color, start, True), f"doc/media/{color}_{start}_garden.gif", is_blue=(color=="blue"))

    print("Done! Rendered all permutations to doc/media/")
"""

content = re.sub(r"def main\(\):.*", main_exec, content, flags=re.DOTALL)

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(content)