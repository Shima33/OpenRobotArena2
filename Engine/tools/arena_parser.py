"""Catalogue RA2 arenas: python script metadata + .map nav grid + .gmf node roles.

Usage: python arena_parser.py <game_dir> [out.json]
"""
import glob, json, os, re, sys


def parse_map(path):
    L = open(path, 'r', encoding='latin1').read().split('\n')
    extent = eval(L[1])
    res = float(L[2])
    cols = int((extent[2] - extent[0]) / res)
    rows = int((extent[1] - extent[3]) / res)
    grid = []
    for l in L[4:4 + rows]:
        t = l.split()
        assert len(t) == cols, (path, len(t), cols)
        grid.append([None if x == '..' else 'wall' if x == 'XX' else 'hazard' if x == '!!' else -int(x) for x in t])
    return {'name': L[0], 'extent': extent, 'resolution': res, 'altitude': float(L[3]),
            'cols': cols, 'rows': rows, 'grid': grid}


def gmf_roles(path):
    """Node roles from the text twin (*_txt.gmf) of an arena model."""
    txt = path[:-4] + '_txt.gmf'
    if not os.path.exists(txt):
        return None
    s = open(txt, 'r', encoding='latin1').read()
    geoms = re.findall(r'\*GEOMOBJECT\s*\{\s*\*NODE_NAME\s+(.+)', s)
    out = {'geoms': [g.strip() for g in geoms], 'lights': len(re.findall(r'\*LIGHT\b', s)), 'points': {}}
    for seg in s.split('*GMID_ATTACHMENTPT')[1:]:
        seg = re.split(r'\*GEOMOBJECT|\*LIGHTOBJECT|\*GMID_ATTACHMENTPT', seg)[0]
        name = re.search(r'\*NODE_NAME\s+"?([^"\n]+?)"?\s*\n', seg)
        ud = re.search(r'USER DATA\s+(.*)', seg, re.S)
        if name:
            out['points'][name.group(1)] = re.sub(r'\s*\n\s*', '; ', ud.group(1).split('}')[0].strip()) if ud else ''
    return out


def parse_script(path):
    s = open(path, 'r', encoding='latin1').read()
    d = {}
    for k in ('name', 'preview'):
        m = re.search(r'^\s+%s\s*=\s*"([^"]*)"' % k, s, re.M)
        if m: d[k] = m.group(1)
    m = re.search(r'^\s+game_types\s*=\s*(\[.*?\])', s, re.M)
    if m: d['game_types'] = eval(m.group(1))
    m = re.search(r'^\s+extent\s*=\s*(\(.*?\))', s, re.M)
    if m: d['extent'] = eval(m.group(1))
    m = re.search(r'SuperArena\.__init__\(self,\s*"([^"]+)"', s)
    if m: d['model'] = m.group(1)
    if 'model' not in d:
        m = re.search(r'KingOfHill\.__init__\(self,\s*"([^"]+)",\s*"([^"]+)",\s*(\d+)', s)
        if m: d['model'] = m.group(1); d['scoring_zone'] = [m.group(2), int(m.group(3))]
    m = re.search(r'^class (\w+)\((\w+(?:\.\w+)?)\)', s, re.M)
    if m: d['class'], d['base'] = m.group(1), m.group(2)
    d['zones'] = {n: int(i) for n, i in re.findall(r'RegisterZone\("([^"]+)"\s*,\s*(\d+)', s)}
    d['hazards'] = sorted(set(re.findall(r'Hazards\.(\w+)\(', s)))
    d['static_cams'] = len(re.findall(r'AddStaticCamera\(', s))
    d['watch_cams'] = len(re.findall(r'AddWatchCamera\(', s))
    d['shadow_triangles'] = len(re.findall(r'AddShadowTriangle\(', s))
    return d


def main(game, out=None):
    arenas = []
    root = os.path.join(game, 'Arenas')
    for py in sorted(glob.glob(os.path.join(root, '*.py'))):
        if os.path.basename(py).lower() in ('__init__.py', 'hazards.py'):
            continue
        a = parse_script(py)
        a['script'] = os.path.basename(py)
        model = a.get('model')
        if model:
            gp = os.path.join(game, model.replace('/', os.sep))
            a['gmf_roles'] = gmf_roles(gp)
            mp = gp[:-4] + '.map'
            if os.path.exists(mp):
                m = parse_map(mp)
                cells = [c for r in m['grid'] for c in r]
                m['summary'] = {'wall': cells.count('wall'), 'hazard': cells.count('hazard'),
                                'empty': cells.count(None),
                                'floor': sum(isinstance(c, int) for c in cells)}
                m.pop('grid')
                a['map'] = m
        arenas.append(a)
    if out:
        json.dump(arenas, open(out, 'w'), indent=1)
    return arenas


if __name__ == '__main__':
    arenas = main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
    for a in arenas:
        m = a.get('map', {})
        print('%-18s %-22s model=%s map=%sx%s zones=%d hazards=%s' % (
            a['script'], a.get('name'), a.get('model'), m.get('cols'), m.get('rows'),
            len(a['zones']), a['hazards']))
