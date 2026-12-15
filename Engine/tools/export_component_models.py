"""Export Components.cfz txt-name -> model path table for the C++ engine (Engine/data/component_models.tsv)."""
import os, sys
sys.path.insert(0, os.path.dirname(__file__))
from cfz import read_cfz, parse_kv

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
files = read_cfz(os.path.join(ROOT, 'Robot Arena 2 v1.4 2022 - Stock', 'Components.cfz'))
out = os.path.join(ROOT, 'Engine', 'data'); os.makedirs(out, exist_ok=True)
rows = []
for name, data in sorted(files.items()):
    kv = parse_kv(data)
    if 'dir' in kv and 'model' in kv:
        rows.append('%s\t%s/%s\t%s\t%s' % (name.lower().replace('/', '\\'), kv['dir'], kv['model'], kv.get('base', ''), kv.get('master', '')))
open(os.path.join(out, 'component_models.tsv'), 'w', newline='\n').write('\n'.join(rows) + '\n')
print(len(rows), 'entries')
