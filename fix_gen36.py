with open('generator_script.py', 'r', encoding='utf-8') as f:
    content = f.read()

# I accidentally bled the gen_full_auto into gen_park_only!
import re

content = re.sub(r'    for i in range\(25\):.*?return kf', '    return kf', content, flags=re.DOTALL, count=1)

with open('generator_script.py', 'w', encoding='utf-8') as f:
    f.write(content)