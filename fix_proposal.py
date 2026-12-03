import re
with open('doc/auto_architect_proposal.py', 'r', encoding='utf-8') as f: code = f.read()
code = code.replace('self.v_al = tk.StringVar(value=" RED\)', 'self.v_al = tk.StringVar(value=\RED\)\n self.c2_combo = None\n self.c3_combo = None')
code = code.replace('ttk.Combobox(c2, textvariable=self.v_c2_tgt', 'self.c2_combo = ttk.Combobox(c2, textvariable=self.v_c2_tgt')
code = code.replace('ttk.Combobox(c3, textvariable=self.v_c3_tgt', 'self.c3_combo = ttk.Combobox(c3, textvariable=self.v_c3_tgt')
def_update_str = 'def update_path(self):'
new_update_str = 'def update_path(self):\n if self.c2_combo and self.c3_combo:\n if self.v_al.get() == \RED\:\n self.c2_combo[\values\] = [\NONE\, \GARDEN\, \RED_PARK_SIDE\, \RED_GARDEN_SIDE\]\n self.c3_combo[\values\] = [\NONE\, \RED_PARK_SIDE\, \RED_GARDEN_SIDE\]\n else:\n self.c2_combo[\values\] = [\NONE\, \GARDEN\, \BLUE_GARDEN_SIDE\, \BLUE_PARK_SIDE\]\n self.c3_combo[\values\] = [\NONE\, \BLUE_GARDEN_SIDE\, \BLUE_PARK_SIDE\]\n if self.v_c2_tgt.get() not in self.c2_combo[\values\]: self.v_c2_tgt.set(\NONE\)\n if self.v_c3_tgt.get() not in self.c3_combo[\values\]: self.v_c3_tgt.set(\NONE\)'
code = code.replace(def_update_str, new_update_str)
with open('doc/auto_architect_proposal.py', 'w', encoding='utf-8') as f: f.write(code)
