with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    lines = f.readlines()

# Replace the bad elif line exactly
for i, l in enumerate(lines):
    if 'elif "INTAKE" in action:' in l:
        lines[i] = '        elif "INTAKE" in action:\n'

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.writelines(lines)
