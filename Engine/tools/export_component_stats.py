"""Exports per-component gameplay and combat stats (from Components.cfz or an extracted dir) to a TSV the engine reads at run time.

usage: export_component_stats.py <Components.cfz | cfz_extracted_dir> <out.tsv>
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import cfz as cfz_mod

CATEGORY_DEFAULTS = {
    'power': (1, 400.0, 0.0),
    'extenders': (2, 100.0, 15.0),
    'mechanics': (3, 400.0, 20.0),
    'mobility': (4, 400.0, 20.0),
    'weapons': (5, 1000.0, 20.0),
    'extras': (6, 1000.0, 60.0),
}


def parse_text(text):
    kv = {}
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith('#') or '=' not in line:
            continue
        k, v = line.split('=', 1)
        kv[k.strip().lower()] = v.strip()
    return kv


def normalize_key(rel):
    rel = rel.replace('/', '\\').lower().lstrip('\\')
    if not rel.startswith('components\\'):
        rel = 'components\\' + rel
    return rel


def parse_material(raw, default_mat, default_scale):
    if not raw:
        return default_mat, default_scale
    s = raw.strip().lower()
    lp = s.find('(')
    name = (s[:lp] if lp != -1 else s).strip()
    mat, scale = default_mat, default_scale
    if name in ('rubber', 'arenium', 'metal'):
        mat = name
        scale = {'rubber': 0.0, 'arenium': 0.5, 'metal': 0.1}[name]
    if lp != -1:
        rp = s.find(')', lp + 1)
        num = (s[lp + 1:rp] if rp != -1 else s[lp + 1:]).strip()
        if num:
            try:
                v = float(num)
                if v >= 0.0:
                    scale = v
            except ValueError:
                pass
    return mat, scale


def load_entries(src):
    entries = {}
    if os.path.isfile(src) and src.lower().endswith('.cfz'):
        for name, data in cfz_mod.read_cfz(src).items():
            if not name.lower().endswith('.txt'):
                continue
            entries[normalize_key(name)] = parse_text(data.decode('latin-1'))
    else:
        for dp, _, files in os.walk(src):
            for f in sorted(files):
                if not f.lower().endswith('.txt'):
                    continue
                full = os.path.join(dp, f)
                rel = normalize_key(os.path.relpath(full, src))
                with open(full, encoding='latin-1') as fh:
                    entries[rel] = parse_text(fh.read())
    return entries


def main(src, out):
    raw_entries = load_entries(src)
    stem_to_key = {os.path.splitext(os.path.basename(k))[0]: k for k in sorted(raw_entries)}
    rows = []
    for key in sorted(raw_entries):
        chain = []
        cur = key
        for _ in range(8):
            if cur not in raw_entries:
                break
            chain.append(cur)
            m = raw_entries[cur].get('master', '').strip().replace('/', '\\').lower()
            if not m:
                break
            has_ext = m.endswith('.txt')
            has_slash = '\\' in m
            lacks_base = 'base' not in raw_entries[cur]
            if not has_ext and not has_slash and not lacks_base:
                break
            nxt = ''
            norm_m = normalize_key(m)
            if norm_m in raw_entries:
                nxt = norm_m
            else:
                stem = m[:-4] if has_ext else m
                nxt = stem_to_key.get(stem, '')
            if not nxt or nxt == cur or nxt in chain:
                break
            cur = nxt

        kv = {}
        for ck in reversed(chain):
            kv.update(raw_entries[ck])
        if 'base' not in kv or not kv['base']:
            continue

        base = kv['base']
        base_low = base.lower()
        p = kv.get('power', '0 0').replace(',', ' ').split()
        speed = float(p[0]) if p else 0.0
        gain = float(p[1]) if len(p) > 1 else 0.0
        b = kv.get('burst', '0 0 0').replace(',', ' ').split()
        bforce = float(b[0]) if b else 0.0
        bspeed = float(b[1]) if len(b) > 1 else 0.0
        bgain = float(b[2]) if len(b) > 2 else 0.0
        pr = [t.strip() for t in kv.get('prismatic', '').split(',')] if 'prismatic' in kv else []
        pbody = pr[1].lower() if len(pr) >= 8 else ''
        pax = float(pr[2]) if len(pr) >= 8 else 0.0
        pay = float(pr[3]) if len(pr) >= 8 else 0.0
        paz = float(pr[4]) if len(pr) >= 8 else 0.0
        plo = float(pr[5]) if len(pr) >= 8 else 0.0
        phi = float(pr[6]) if len(pr) >= 8 else 0.0
        pdamp = float(pr[7]) if len(pr) >= 8 else 0.0
        attaching = kv.get('attaching', '').strip().lower()
        contact = kv.get('contact', '').strip().lower()
        elec_total = float(kv.get('electotal', 0))
        elec_rate = float(kv.get('elecmaxinoutrate', 0))
        air_total = float(kv.get('airtotal', 0))
        air_rate = float(kv.get('airmaxinoutrate', 0))
        mass_override = float(kv.get('mass', 0))

        # Combat defaults
        if base_low == 'weapon':
            cat, def_hp, def_fr = 5, 1000.0, 20.0
            def_mat, def_scale = 'metal', 0.8
        elif base_low == 'wheel':
            cat, def_hp, def_fr = 4, 400.0, 20.0
            def_mat, def_scale = 'rubber', 0.0
        elif base_low in ('battery', 'airtank', 'controlboard'):
            cat, def_hp, def_fr = 1, 400.0, 0.0
            def_mat, def_scale = 'metal', 0.1
        else:
            cat, def_hp, def_fr = 3, 400.0, 20.0
            def_mat, def_scale = 'metal', 0.1

        if 'type' in kv and kv['type'].strip().lower() in CATEGORY_DEFAULTS:
            cat, def_hp, def_fr = CATEGORY_DEFAULTS[kv['type'].strip().lower()]

        piercing = float(kv.get('piercing', 0.0))
        concussion = float(kv.get('concussion', 1.0))
        mat, dscale = parse_material(kv.get('material', ''), def_mat, def_scale)
        hp = float(kv['hitpoints']) if 'hitpoints' in kv and float(kv['hitpoints']) > 0 else def_hp
        fr = float(kv['fracture']) if 'fracture' in kv and float(kv['fracture']) >= 0 else def_fr
        dmg_raw = kv.get('damageable', 'true').strip().lower()
        damageable = 0 if dmg_raw in ('false', '0') else 1
        normal = ' '.join(kv.get('normal', '').replace(',', ' ').split())

        rows.append((
            key, base, speed, gain, float(kv.get('grip', 1)), float(kv.get('resistance', 0.2)),
            bforce, bspeed, bgain, pbody, pax, pay, paz, plo, phi, pdamp, attaching, contact,
            elec_total, elec_rate, air_total, air_rate, mass_override,
            cat, piercing, concussion, mat, dscale, hp, fr, damageable, normal,
        ))

    with open(out, 'w', encoding='utf-8', newline='\n') as o:
        o.write('# file\tbase\tspeed\tgain\tgrip\tresistance\tburst_force\tburst_speed\tburst_gain\t'
                'prismatic_body\tp_ax\tp_ay\tp_az\tp_lo\tp_hi\tp_damp\tattaching\tcontact\t'
                'elec_total\telec_rate\tair_total\tair_rate\tmass\t'
                'category\tpiercing\tconcussion\tmaterial\tdamage_scale\thitpoints\tfracture\tdamageable\tnormal\n')
        for r in rows:
            o.write(('%s\t%s\t%g\t%g\t%g\t%g\t%g\t%g\t%g\t%s\t%g\t%g\t%g\t%g\t%g\t%g\t%s\t%s\t'
                     '%g\t%g\t%g\t%g\t%g\t%d\t%g\t%g\t%s\t%g\t%g\t%g\t%d\t%s\n') % r)
    print(len(rows), 'components ->', out)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
