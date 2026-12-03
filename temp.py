import re
with open('doc/interactive_auto.py', 'r') as f: code = f.read()
match = re.search(r'def on_left.{0,1000}', code, re.DOTALL)
if match: print(match.group())
