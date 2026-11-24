with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    lines = f.readlines()

for i, l in enumerate(lines):
    if 'elif "INTAKE" in action:' in l:
        print(f"Line {i}: {repr(l)}")
        print(f"Line {i-1}: {repr(lines[i-1])}")
        print(f"Line {i-2}: {repr(lines[i-2])}")
        break