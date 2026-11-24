with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

content = content.replace('is_blue=(color=="blue")', '')
content = content.replace('render_gif(gen_park_only(color, start), f"doc/media/{color}_{start}_park_only.gif", )', 'render_gif(gen_park_only(color, start), f"doc/media/{color}_{start}_park_only.gif")')
content = content.replace('render_gif(gen_full_auto(color, start, False), f"doc/media/{color}_{start}_standard.gif", )', 'render_gif(gen_full_auto(color, start, False), f"doc/media/{color}_{start}_standard.gif")')
content = content.replace('render_gif(gen_full_auto(color, start, True), f"doc/media/{color}_{start}_garden.gif", )', 'render_gif(gen_full_auto(color, start, True), f"doc/media/{color}_{start}_garden.gif")')

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(content)
