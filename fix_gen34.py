with open('generator_script.py', 'r', encoding='utf-8') as f:
    lines = f.readlines()

lines[58] = "        elif start_pos == \"opposite\":\n"

with open('generator_script.py', 'w', encoding='utf-8') as f:
    f.writelines(lines)