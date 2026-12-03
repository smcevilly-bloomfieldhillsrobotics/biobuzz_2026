import codecs
code = codecs.open('doc/auto_architect_proposal.py', 'r', 'utf-8').read()
old_str = 'def update_path(self):'
new_str = 'def update_path(self):\n        if hasattr(self, " v_c2_tgt\) and hasattr(self, \v_c3_tgt\):\n try:\n if self.v_al.get() == \RED\:\n self.v_c2_tgt.master.children[\!combobox2\][\values\] = [\NONE\, \GARDEN\, \RED_PARK_SIDE\, \RED_GARDEN_SIDE\]\n self.v_c3_tgt.master.children[\!combobox\][\values\] = [\NONE\, \RED_PARK_SIDE\, \RED_GARDEN_SIDE\]\n else:\n self.v_c2_tgt.master.children[\!combobox2\][\values\] = [\NONE\, \GARDEN\, \BLUE_GARDEN_SIDE\, \BLUE_PARK_SIDE\]\n self.v_c3_tgt.master.children[\!combobox\][\values\] = [\NONE\, \BLUE_GARDEN_SIDE\, \BLUE_PARK_SIDE\]\n except: pass'
code = code.replace(old_str, new_str)
codecs.open('doc/auto_architect_proposal.py', 'w', 'utf-8').write(code)
