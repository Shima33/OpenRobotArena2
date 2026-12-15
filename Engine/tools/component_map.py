"""Map Components.cfz entries -> .gmf models and parsed physics data. Writes data/components.json and docs/component_map.md."""
import sys, os, json, collections
sys.path.insert(0, os.path.dirname(__file__))
from cfz import read_cfz, parse_kv
from gmf_parser import parse_gmf

ROOT = r'V:\Github\ra2_decomp'
OBJ = ROOT + r'\work\obj'
files = read_cfz(ROOT + r'\Robot Arena 2 v1.4 2022 - Stock\Components.cfz')
gmfs = {f[:-4] for f in os.listdir(OBJ) if f.endswith('.gmf')}


def summarize(key):
    d = open('%s\\%s.gmf' % (OBJ, key), 'rb').read()
    if d[:3] != b'GMI':
        return {'binary': False}
    t = parse_gmf(d); s = {'binary': True, 'geom': 0, 'verts': 0, 'faces': 0, 'attach': [], 'bodies': [], 'constraints': [], 'dashpots': 0, 'collision': collections.Counter()}
    for k, items in t['items']:
        if k != 'objects': continue
        for o in items:
            ty = o['type']
            if ty == 2: s['geom'] += 1; s['verts'] += o['mesh']['nv']; s['faces'] += o['mesh']['nf']
            elif ty == 24: s['collision']['mesh'] += 1
            elif ty == 25: s['collision']['box'] += 1
            elif ty == 21: s['attach'].append(o['name'])
            elif ty == 31:
                def walk(bs):
                    for b in bs:
                        s['bodies'].append({'name': b['name'], 'mass': round(b['mass'], 4), 'elast': round(b['elast'], 4), 'fric': round(b['fric'], 4), 'geo': b['geoproxy']})
                        walk(b['kids'])
                walk(o['bodies'])
            elif ty == 42:
                for c in o['constraints']: s['constraints'].append({'type': {47: 'hinge', 46: 'wheel', 53: 'p2p'}[c['type']], 'name': c['name'], 'b1': c['b1'], 'b2': c['b2']})
            elif ty in (48, 49): s['dashpots'] += 1
    s['collision'] = dict(s['collision'])
    return s


comps, used = {}, set()
for name, data in files.items():
    kv = parse_kv(data)
    if 'model' not in kv or 'dir' not in kv:
        comps[name] = {'cfg': kv, 'gmf': None}; continue
    key = 'Components__%s__%s' % (kv['dir'], kv['model'][:-4])
    hit = next((g for g in gmfs if g.lower() == key.lower()), None)
    comps[name] = {'cfg': kv, 'gmf': hit}
    if hit:
        used.add(hit); comps[name]['model'] = summarize(hit)

orphans = sorted(g for g in gmfs if g not in used)
os.makedirs(ROOT + r'\data', exist_ok=True)
json.dump({'components': comps, 'unmatched_gmf': orphans}, open(ROOT + r'\data\components.json', 'w'), indent=1)

L = ['# Components.cfz -> .gmf map', '', '%d cfz entries, %d matched to a .gmf, %d .gmf files unmatched.' % (len(comps), sum(1 for c in comps.values() if c['gmf']), len(orphans)), '',
     '| cfz entry | name | type | base | gmf | geoms | bodies (mass) | constraints |', '|---|---|---|---|---|---|---|---|']
for n, c in sorted(comps.items()):
    k = c['cfg']; m = c.get('model') or {}
    L.append('| %s | %s | %s | %s | %s | %s | %s | %s |' % (n.replace('Components\\', ''), k.get('name', ''), k.get('type', ''), k.get('base', ''), c['gmf'] and c['gmf'].split('__', 1)[1] or 'NONE',
             m.get('geom', ''), ', '.join('%s=%s' % (b['name'], b['mass']) for b in m.get('bodies', [])), ', '.join(x['type'] for x in m.get('constraints', []))))
L += ['', '## Unmatched .gmf (arenas, props, etc.)', ''] + ['- ' + o for o in orphans]
open(ROOT + r'\docs\component_map.md', 'w').write('\n'.join(L) + '\n')
print(len(comps), sum(1 for c in comps.values() if c['gmf']), len(orphans))
print([n for n, c in comps.items() if not c['gmf']][:20])
