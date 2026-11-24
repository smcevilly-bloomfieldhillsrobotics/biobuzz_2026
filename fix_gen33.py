with open('generator_script.py', 'r', encoding='utf-8') as f:
    lines = f.readlines()

# The "else" block is missing indentation
for i in range(52, 58):
    lines[i] = "    " + lines[i]

with open('generator_script.py', 'w', encoding='utf-8') as f:
    f.writelines(lines)