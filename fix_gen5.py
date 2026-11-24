with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    lines = f.readlines()

new_lines = []
skip = False
for line in lines:
    if line.strip() == 'def generate_red_std_routine():':
        skip = True
    if line.strip() == "if __name__ == '__main__':":
        skip = False

    if not skip:
        new_lines.append(line)

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.writelines(new_lines)
