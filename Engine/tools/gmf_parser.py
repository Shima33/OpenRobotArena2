"""Standalone Robot Arena 2 binary .gmf parser (clean-room from docs/gmf_format.md + exe reader analysis).

parse_gmf(bytes) -> dict tree; to_gma(tree) -> GMA-style text for validation against GMI2OBJ output.
Usage: python gmf_parser.py file.gmf [out.gma]
"""
import struct, sys


class R:
    def __init__(s, data, pos=0):
        s.d, s.p = data, pos

    def i(s):
        v = struct.unpack_from("<i", s.d, s.p)[0]; s.p += 4; return v

    def f(s):
        v = struct.unpack_from("<f", s.d, s.p)[0]; s.p += 4; return v

    def b(s):
        v = s.d[s.p]; s.p += 1; return v

    def str(s):
        n = s.i()
        if n == 0:
            return ""
        v = s.d[s.p:s.p + n].rstrip(b"\x00").decode("latin-1"); s.p += n; return v

    def rgb(s):
        v = s.d[s.p:s.p + 3]; s.p += 4; return "0x" + v.hex()

    def fl(s, n):
        return [s.f() for _ in range(n)]

    def hdr(s):
        return (s.i(), s.i(), s.i())

    def eof(s):
        return s.p >= len(s.d)


def node_tm(r, stats):
    while r.d[r.p] == 0:
        r.p += 1; stats["tm_zero_skips"] = stats.get("tm_zero_skips", 0) + 1
    t, v, v2 = r.hdr()
    assert (t, v) == (17, 2), "NODE_TM expected, got %s at %d" % ((t, v, v2), r.p)
    name = r.str()
    return {"name": name, "rows": [r.fl(3) for _ in range(4)]}


def texture_list(r, stats):
    out = []
    for _ in range(r.i()):
        t, v, v2 = r.hdr()
        assert t == 15 and v in (2, 4), (t, v, r.p)
        m = {"name": r.str(), "cls": r.str(), "bitmap": r.str(), "amount": r.f(), "style": r.i(), "type": r.i()}
        m["uo"], m["vo"], m["ut"], m["vt"], m["angle"], m["blur"], m["bluroff"], m["noiseamt"], m["noisesize"] = r.fl(9)
        m["noiselevel"] = r.i(); m["noisephase"] = r.f()
        m["invert"] = r.i(); m["colormap"] = r.i(); m["filter"] = r.i(); m["channel"] = r.i()
        n = r.i()
        if n > 0:
            t2, v2_, _ = r.hdr(); assert (t2, v2_) == (14, 2)
            m["sub"] = texture_list(r, stats)
        out.append(m)
    return out


def material_list(r, stats):
    out = []
    for _ in range(r.i()):
        t, v, v2 = r.hdr()
        assert (t, v) == (8, 2), (t, v, r.p)
        m = {"ref": r.i(), "name": r.str(), "cls": r.str(), "amb": r.rgb(), "dif": r.rgb(), "spec": r.rgb()}
        m["shine"], m["shinestr"], m["transp"], m["wire"] = r.fl(4)
        m["shading"] = r.i(); m["xpfall"] = r.f(); m["selfillum"] = r.f(); m["prop"] = r.i(); m["xptype"] = r.i()
        n = r.i()
        m["textures"] = []
        if n > 0:
            t2, v2_, _ = r.hdr(); assert (t2, v2_) == (14, 2)
            m["textures"] = texture_list(r, stats)
        n = r.i()
        m["sub"] = []
        if n > 0:
            t2, v2_, _ = r.hdr(); assert (t2, v2_) == (7, 2)
            m["sub"] = material_list(r, stats)
        out.append(m)
    return out


def mesh(r, stats):
    t, v, v2 = r.hdr()
    assert t == 16 and v in (2, 4), (t, v, r.p)
    m = {"time": r.i(), "nv": r.i(), "nf": r.i(), "ntv": r.i(), "ncv": r.i(), "mat": r.i()}
    m["verts"] = [r.fl(3) for _ in range(m["nv"])]
    m["faces"] = [[r.i(), r.i(), r.i(), r.i()] for _ in range(m["nf"])]
    m["tverts"] = []; m["tfaces"] = []
    if m["ntv"] > 0:
        m["tverts"] = [r.fl(3) for _ in range(m["ntv"])]
        m["tfaces"] = [[r.i(), r.i(), r.i()] for _ in range(m["nf"])]
    m["channels"] = []
    if r.i():
        for _ in range(r.i()):
            ch = {"no": r.i()}
            nst = r.i(); r.i(); ch["nsf"] = r.i(); r.p += 16
            ch["tverts"] = [r.fl(3) for _ in range(nst)]
            ch["tfaces"] = [[r.i(), r.i(), r.i()] for _ in range(m["nf"])]
            m["channels"].append(ch)
    m["cverts"] = []; m["cfaces"] = []
    if m["ncv"] > 0:
        m["cverts"] = [r.fl(3) for _ in range(m["ncv"])]
        m["cfaces"] = [[r.i(), r.i(), r.i()] for _ in range(m["nf"])]
    m["normals"] = []
    for _ in range(m["nf"]):
        m["normals"].append((r.fl(3), [r.fl(3) for _ in range(3)]))
    m["backface"] = r.i()
    return m


def phys(r, t, v, stats):
    o = {"type": t, "name": r.str()}
    if t == 21 and v == 2:
        o["tm"] = node_tm(r, stats); o["userdata"] = r.str()
    elif t == 25 and v == 2:
        o["tm"] = node_tm(r, stats); o["lwh"] = r.fl(3)
    elif t == 30 and v == 2:
        o["g"] = r.fl(3); o["worldscale"] = r.f(); o["tol"] = r.f(); o["resolver"] = r.i()
        o["drag"] = r.b(); o["lin"] = r.f(); o["ang"] = r.f(); o["deact"] = r.b()
        o["short"] = r.f(); o["long"] = r.f(); o["subspace"] = r.b(); o["upts"] = r.f(); o["pairs"] = r.i()
    elif t == 31 and v == 4:
        o["ndis"] = r.i(); o["solver"] = r.i()
        t2, v2, _ = r.hdr(); assert (t2, v2) == (33, 2), (t2, v2, r.p)
        def bodies():
            out = []
            for _ in range(r.i()):
                t3, v3, _ = r.hdr(); assert (t3, v3) == (32, 4), (t3, v3, r.p)
                b = {"name": r.str(), "mass": r.f(), "elast": r.f(), "fric": r.f(), "opt": r.f(),
                     "unyield": r.i(), "simgeo": r.i(), "geoproxy": r.str(),
                     "usedisp": r.b(), "nocoll": r.b(), "inactive": r.b(), "dispproxy": r.str()}
                b["tm"] = node_tm(r, stats); b["geotype"] = r.i(); b["children"] = r.i()
                b["kids"] = []
                if b["children"] > 0:
                    t4, v4, _ = r.hdr(); assert (t4, v4) == (33, 2), (t4, v4, r.p)
                    b["kids"] = bodies()
                out.append(b)
            return out
        o["bodies"] = bodies()
        o["dispairs"] = []
        if o["ndis"] > 0:
            t2, v2, _ = r.hdr(); assert (t2, v2) == (51, 2), (t2, v2, r.p)
            for _ in range(r.i()):
                o["dispairs"].append((r.str(), r.str()))
    elif t == 42 and v == 3:
        o["threshold"] = r.f(); o["rbname"] = r.str(); n = r.i(); o["constraints"] = []
        if n > 0:
            t2, v2, _ = r.hdr(); assert (t2, v2) == (44, 2), (t2, v2, r.p)
            for _ in range(r.i()):
                t3, v3, _ = r.hdr()
                c = {"type": t3, "name": r.str()}
                c["tm"] = node_tm(r, stats); c["b1"] = r.str(); c["b2"] = r.str()
                if t3 == 47:
                    c["point"] = r.fl(3); c["axis"] = r.fl(3); c["limited"] = r.b()
                    c["friction"] = r.f(); c["limits"] = r.fl(2)
                elif t3 == 46:
                    c["point"] = r.fl(3); c["axis"] = r.fl(3); c["susp"] = r.fl(3)
                    c["limits"] = r.fl(2); c["sfric"] = r.f(); c["speed"] = r.f(); c["gain"] = r.f()
                elif t3 == 53:
                    c["p"] = r.fl(6)
                else:
                    raise AssertionError("unknown constraint %d at %d" % (t3, r.p))
                o["constraints"].append(c)
    elif t in (48, 49):
        o["tm"] = node_tm(r, stats); o["b1"] = r.str(); o["b2"] = r.str()
        o["strength"] = r.f(); o["damping"] = r.f(); o["interpen"] = r.b()
        o["points"] = r.fl(8 if t == 48 else 4)
    else:
        raise AssertionError("unhandled object %s v%s at %d" % (t, v, r.p))
    return o


def object_list(r, stats, ra1):
    objs = []
    for _ in range(r.i()):
        pos = r.p
        t, v, v2 = r.hdr()
        if (t == 2 and v in (2, 4)) or (t == 24 and v == 2):
            o = {"type": t, "name": r.str(), "parent": "", "shade": 0}
            if t != 24 and not ra1:
                o["parent"] = r.str(); o["shade"] = r.b()
            o["tm"] = node_tm(r, stats); o["mesh"] = mesh(r, stats)
        elif t == 5 and v in (2, 3):
            o = {"type": 5, "name": r.str()}
            o["tm"] = node_tm(r, stats); o["tm2"] = node_tm(r, stats) if r.i() else None
            o["ltype"] = r.i(); o["shadow"] = r.i(); o["use"] = r.i(); o["color"] = r.rgb()
            o["intens"] = r.f(); o["aspect"] = r.f()
            o["hotspot"], o["falloff"], o["attns"], o["attne"] = r.fl(4)
            o["tdist"] = r.f(); o["farattn"] = r.i()
        elif t == 4 and v == 2:
            o = {"type": 4, "name": r.str()}
            o["tm"] = node_tm(r, stats); o["tm2"] = node_tm(r, stats) if r.i() else None
            o["ctype"] = r.i()
            o["hither"], o["yon"], o["near"], o["far"], o["fov"], o["tdist"] = r.fl(6)
        else:
            o = phys(r, t, v, stats)
        o["hdr"] = (t, v, v2); o["pos"] = pos
        objs.append(o)
    r.p += 8
    return objs


def parse_gmf(data):
    assert data[:3] == b"GMI", "not a GMF"
    r = R(data, 3)
    out = {"version": r.i(), "items": []}
    stats = {}
    ra1 = 0
    while not r.eof():
        t, v, v2 = r.hdr()
        if t in (1, 2, 3) and v == 0:
            ra1 = 1 if t in (2, 3) else 0
            assert v2 == 15
            out["items"].append(("model", None))
        elif t == 1 and v == 2:
            out["items"].append(("scene", {"name": r.str(), "first": r.i(), "last": r.i(), "speed": r.i(),
                                           "tpf": r.i(), "bg": r.rgb(), "amb": r.rgb()}))
        elif t == 7 and v == 2:
            out["items"].append(("materials", material_list(r, stats)))
        elif t == 18 and v == 2:
            out["items"].append(("objects", object_list(r, stats, ra1)))
        else:
            raise AssertionError("unexpected top-level %s at %d" % ((t, v, v2), r.p))
    out["stats"] = stats
    return out


def F(x):
    return "%f" % x


def to_gma(tree):
    """Emit a whitespace-insensitive token stream resembling the GMA text (for diffing)."""
    L = []
    w = L.append

    def tm(t):
        w("*NODE_TM"); w("*NODE_NAME %s" % (t["name"] or "(null)"))
        for i, row in enumerate(t["rows"]):
            w("*TM_ROW%d %s %s %s" % (i, F(row[0]), F(row[1]), F(row[2])))

    w("GMA"); w("*GABRIEL_ASCIIEXPORT %d" % tree["version"])
    for kind, d in tree["items"]:
        if kind == "scene":
            w("*SCENE_FILENAME %s" % d["name"])
            w("%d %d %d %d %s %s" % (d["first"], d["last"], d["speed"], d["tpf"], d["bg"], d["amb"]))
        elif kind == "materials":
            def mats(ms):
                w("*MATERIAL_COUNT %d" % len(ms))
                for m in ms:
                    w("*MATERIAL %d %s %s %s %s %s" % (m["ref"], m["name"], m["cls"], m["amb"], m["dif"], m["spec"]))
                    if m["sub"]: mats(m["sub"])
            mats(d)
        elif kind == "objects":
            w("*OBJECT_COUNT %d" % len(d))
            for o in d:
                w("*OBJ %d %s" % (o["type"], o["name"]))
                if "tm" in o: tm(o["tm"])
                if "mesh" in o:
                    m = o["mesh"]
                    w("*MESH %d %d %d %d" % (m["nv"], m["nf"], m["ntv"], m["ncv"]))
                    for v in m["verts"]: w("V %s %s %s" % tuple(F(x) for x in v))
                    for f in m["faces"]: w("F %d %d %d %d" % tuple(f))
                    for v in m["tverts"]: w("TV %s %s %s" % tuple(F(x) for x in v))
                    for f in m["tfaces"]: w("TF %d %d %d" % tuple(f))
                    for fn, vns in m["normals"]:
                        w("FN %s %s %s" % tuple(F(x) for x in fn))
                        for vn in vns: w("VN %s %s %s" % tuple(F(x) for x in vn))
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    tree = parse_gmf(open(sys.argv[1], "rb").read())
    print("parsed OK; stats:", tree["stats"], file=sys.stderr)
    for kind, d in tree["items"]:
        if kind == "objects":
            from collections import Counter
            print(Counter(o["type"] for o in d), file=sys.stderr)
    if len(sys.argv) > 2:
        open(sys.argv[2], "w", encoding="utf-8", newline="").write(to_gma(tree))
