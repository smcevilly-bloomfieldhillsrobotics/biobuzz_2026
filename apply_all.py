import codecs

def update_interactive():
    with codecs.open('doc/interactive_auto.py', 'r', 'utf-8') as f: code = f.read()
    code = code.replace('"options": ["NONE", "GARDEN", "FLOWER_1", "FLOWER_2", "FLOWER_3", "FLOWER_4"]', '"options": ["NONE", "GARDEN", "RED_PARK_SIDE", "RED_GARDEN_SIDE", "BLUE_GARDEN_SIDE", "BLUE_PARK_SIDE"]')
    code = code.replace('"options": ["NONE", "FLOWER_1", "FLOWER_2", "FLOWER_3", "FLOWER_4"]', '"options": ["NONE", "RED_PARK_SIDE", "RED_GARDEN_SIDE", "BLUE_GARDEN_SIDE", "BLUE_PARK_SIDE"]')
    new_func = """def update_menu_visibility(self):
        al = self.get_val("alliance")
        for item in self.config:
            if item["key"] == "c2Target":
                item["options"] = ["NONE", "GARDEN", "RED_PARK_SIDE", "RED_GARDEN_SIDE"] if al == "RED" else ["NONE", "GARDEN", "BLUE_GARDEN_SIDE", "BLUE_PARK_SIDE"]
                if item["val"] not in item["options"]: item["val"] = "NONE"
            elif item["key"] == "c3Target":
                item["options"] = ["NONE", "RED_PARK_SIDE", "RED_GARDEN_SIDE"] if al == "RED" else ["NONE", "BLUE_GARDEN_SIDE", "BLUE_PARK_SIDE"]
                if item["val"] not in item["options"]: item["val"] = "NONE"
"""
    code = code.replace('def update_menu_visibility(self):', new_func)
    with codecs.open('doc/interactive_auto.py', 'w', 'utf-8') as f: f.write(code)

def update_architect():
    with codecs.open('doc/auto_architect_proposal.py', 'r', 'utf-8') as f: code = f.read()
    new_func2 = """def update_path(self):
        if hasattr(self, "v_al") and hasattr(self, "v_c2_tgt") and hasattr(self, "v_c3_tgt"):
            try:
                if self.v_al.get() == "RED":
                    self.v_c2_tgt.master.children["!combobox2"]["values"] = ["NONE", "GARDEN", "RED_PARK_SIDE", "RED_GARDEN_SIDE"]
                    self.v_c3_tgt.master.children["!combobox"]["values"] = ["NONE", "RED_PARK_SIDE", "RED_GARDEN_SIDE"]
                else:
                    self.v_c2_tgt.master.children["!combobox2"]["values"] = ["NONE", "GARDEN", "BLUE_GARDEN_SIDE", "BLUE_PARK_SIDE"]
                    self.v_c3_tgt.master.children["!combobox"]["values"] = ["NONE", "BLUE_GARDEN_SIDE", "BLUE_PARK_SIDE"]
                if self.v_c2_tgt.get() not in self.v_c2_tgt.master.children["!combobox2"]["values"]: self.v_c2_tgt.set("NONE")
                if self.v_c3_tgt.get() not in self.v_c3_tgt.master.children["!combobox"]["values"]: self.v_c3_tgt.set("NONE")
            except: pass
"""
    code = code.replace('def update_path(self):', new_func2)
    code = code.replace('["NONE", "GARDEN", "FLOWER_1", "FLOWER_2", "FLOWER_3", "FLOWER_4"]', '["NONE", "GARDEN", "RED_PARK_SIDE", "RED_GARDEN_SIDE"]')
    code = code.replace('["NONE", "FLOWER_1", "FLOWER_2", "FLOWER_3", "FLOWER_4"]', '["NONE", "RED_PARK_SIDE", "RED_GARDEN_SIDE"]')
    with codecs.open('doc/auto_architect_proposal.py', 'w', 'utf-8') as f: f.write(code)

def update_showcase():
    with codecs.open('doc/gui_auto_showcase.py', 'r', 'utf-8') as f: code = f.read()
    code = code.replace('FLOWER_1', 'RED_PARK_SIDE').replace('FLOWER_2', 'BLUE_GARDEN_SIDE').replace('FLOWER_3', 'BLUE_PARK_SIDE').replace('FLOWER_4', 'RED_GARDEN_SIDE')
    with codecs.open('doc/gui_auto_showcase.py', 'w', 'utf-8') as f: f.write(code)

update_interactive()
update_architect()
update_showcase()
