import codecs
code = codecs.open('doc/interactive_auto.py', 'r', 'utf-8').read()
code = code.replace('" options\: [\NONE\, \GARDEN\, \RED_PARK_SIDE\, \BLUE_GARDEN_SIDE\, \BLUE_PARK_SIDE\, \RED_GARDEN_SIDE\]', '\options\: [\NONE\, \GARDEN\, \RED_PARK_SIDE\, \RED_GARDEN_SIDE\, \BLUE_GARDEN_SIDE\, \BLUE_PARK_SIDE\]')
codecs.open('doc/interactive_auto.py', 'w', 'utf-8').write(code)
