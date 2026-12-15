"""Parser for Robot Arena 2 .bot files (text with embedded binary TGAs)."""
import struct, sys, json, os


class R:
    def __init__(self, b):
        self.b, self.p = b, 0

    def line(self):
        i = self.b.find(b'\n', self.p)
        if i < 0:
            s = self.b[self.p:]; self.p = len(self.b)
        else:
            s = self.b[self.p:i]; self.p = i + 1
        return s.rstrip(b'\r').decode('latin-1')

    def peek(self):
        p = self.p; s = self.line(); self.p = p; return s

    def int(self): return int(self.line().split()[0])
    def floats(self, n=None):
        v = [float(x) for x in self.line().split()]
        assert n is None or len(v) == n, (n, v, self.p)
        return v

    def eof(self): return self.p >= len(self.b)

    def tga(self):
        h = self.b[self.p:self.p + 18]
        w, hh = struct.unpack('<HH', h[12:16]); bpp = h[16]
        assert h[2] == 2 and bpp in (24, 32) and 0 < w <= 4096 and 0 < hh <= 4096, ('bad tga', h.hex(), self.p)
        n = 18 + w * hh * bpp // 8
        d = self.b[self.p:self.p + n]; self.p += n
        return {'w': w, 'h': hh, 'bpp': bpp, 'size': n, 'data': d}


def mesh(r):
    c = {}
    flags, nv, ni, nf = [int(x) for x in r.line().split()]
    c['mesh_flags'] = flags
    ng = r.int()
    c['groups'] = [[int(x) for x in r.line().split()] for _ in range(ng)]  # idxcount facecount ptcount mat
    assert r.line() == 'RAW'
    c['normals'] = [r.floats(3) for _ in range(nv)]
    c['uvs'] = [r.floats(2) for _ in range(nv)]
    c['points'] = [r.floats(3) for _ in range(nv)]
    c['indices'] = [r.int() for _ in range(ni)]
    return c


def chassis(r, ver):
    c = {}
    nb = r.int(); c['bottom'] = [r.floats(2) for _ in range(nb)]
    nt = r.int(); c['top'] = [r.floats(2) for _ in range(nt)]
    c['height'], c['faces_hint'] = (lambda v: (v[0], int(v[1])))(r.floats(2))
    c['has_mesh'] = r.line() == 'true'
    if c['has_mesh']:
        c.update(mesh(r))
    c['has_tex'] = r.line() == 'true'
    if c['has_tex']:
        t = r.tga(); t.pop('data'); c['tex'] = t
    # texture layout: polygons, rects, faces, corners
    if not c['has_mesh']:
        c['armor'] = r.floats()
        c['armor_extra'] = None
        c['nodes'] = []
        return c
    if r.peek() in ('true', 'false'):
        c['layout_flag'] = r.line() == 'true'
    ng = r.int()
    c['tex_polys'] = []
    for _ in range(ng):
        n = r.int(); c['tex_polys'].append([r.floats(2) for _ in range(n)])
    nr = r.int(); c['tex_rects'] = [r.floats() for _ in range(nr)]
    nf = r.int(); c['face_list'] = [[int(x) for x in r.line().split()] for _ in range(nf)]
    nc = r.int(); c['corners'] = [[int(x) for x in r.line().split()] for _ in range(nc)]
    c['armor'] = r.floats()
    c['armor_extra'] = r.floats()
    c['nodes'] = []
    if ver in ('1.11', '1.12'):
        nn = r.int()
        for _ in range(nn):
            pos = r.floats(3); k = r.int(); c['nodes'].append({'pos': pos, 'refs': [r.int() for _ in range(k)]})
    return c


def component(r, ver):
    d = {'parent': r.int(), 'parent_mount': r.int(), 'mount': r.int()}
    d['pos'] = r.floats(3); d['quat'] = r.floats(4); d['angle'], d['height'] = r.floats(2)
    d['type'] = r.line(); d['file'] = r.line()
    if d['type'] == 'Chassis':
        d['chassis'] = chassis(r, ver)
    elif d['type'] == 'BurstMotor':
        d['burst_limits'] = r.floats(2)
    elif d['type'] == 'SmartZone':
        d['zone_name'] = r.line()
    if d['type'] != 'Chassis' and r.peek() == 'true':
        r.line(); d['mesh'] = mesh(r)
    return d


def parse_bot(b):
    r = R(b)
    bot = {'version': r.line()}
    assert bot['version'] in ('1.07', '1.08', '1.11', '1.12'), bot['version']
    bot['name'] = r.line().split(':', 1)[1].strip()
    bot['class'] = int(r.line().split(':')[1])
    if bot['version'] == '1.12':
        bot['flag'] = r.int()
    bot['has_thumb'] = r.line() == 'true'
    if bot['has_thumb']:
        t = r.tga(); t.pop('data'); bot['thumb'] = t
    n = r.int()
    bot['components'] = [component(r, bot['version']) for _ in range(n)]
    bot['orientation'] = 0.0
    if bot['version'] in ('1.11', '1.12'):
        if r.peek() in ('true', 'false'):
            bot['trailer_flag'] = r.line() == 'true'
        bot['orientation'] = float(r.line())
    bot['controls'] = []
    for _ in range(r.int()):
        name = r.line().split(':', 1)[1].strip()
        kind = [int(x) for x in r.line().split()]
        binds = []
        for _ in range(r.int()):
            v = [int(x) for x in r.line().split()]
            binds.append({'device': v[:-2] if len(v) > 3 else v[:1], 'key': v[-2], 'x': v[-1]})
        bot['controls'].append({'name': name, 'kind': kind, 'bindings': binds})
    bot['links'] = []
    for _ in range(r.int()):
        comp = r.int(); fn = r.line()
        c, a, b2 = [int(x) for x in r.line().split()]
        bot['links'].append({'component': comp, 'function': fn, 'control': c, 'axis': a, 'invert': b2})
    bot['trailing'] = r.b[r.p:r.p + 80]
    bot['eof'] = r.eof()
    return bot


if __name__ == '__main__':
    import glob
    for f in sys.argv[1:]:
        try:
            bot = parse_bot(open(f, 'rb').read())
            print('OK ' if bot['eof'] else 'TRAIL', f, bot['version'], bot['name'], len(bot['components']), bot['trailing'][:30])
        except Exception as e:
            print('FAIL', f, repr(e)[:150])
