import re

with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

# Make robot_color a parameter for visualizer UI logic
render_override = """        r_color = "#d32f2f" if color == "red" else "#1976d2"
        b_color = "#ff7043" if color == "red" else "#42a5f5"
        for start in ["std", "45", "opposite"]:"""

content = re.sub(
    r'        r_color = "#d32f2f" if color == "red" else "#1976d2".*?for start in \["std", "45", "opposite"\]:',
    render_override,
    content,
    flags=re.DOTALL
)

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(content)
