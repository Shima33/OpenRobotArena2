"""CFZ (CFL3) archive reader.
Layout: 'CFL3', u32 indexOffset, u32 indexUsize, then data entries; each entry = [u32 csize][u32 usize][zlib stream of csize-4 bytes, adler omitted].
Index at indexOffset: [u32 1][u32 csize][u32 usize][stream]; trailer = [u32 ?]['3CFL'].
Index record: u32 usize, u32 entryOffset, u32 flag(1), u16 nameLen, name (backslash path)."""
import zlib, struct, sys


def _inflate(blob):
    return zlib.decompressobj(-15).decompress(blob[2:])


def read_cfz(path):
    b = open(path, 'rb').read()
    assert b[:4] == b'CFL3' and b[-4:] == b'3CFL'
    idx_off, idx_us = struct.unpack_from('<2I', b, 4)
    _, cs, us = struct.unpack_from('<3I', b, idx_off)
    idx = _inflate(b[idx_off + 12:idx_off + 8 + cs])
    assert len(idx) == idx_us, (len(idx), idx_us)
    files, p = {}, 0
    while p < len(idx):
        usize, off, flag, nl = struct.unpack_from('<IIIH', idx, p); p += 14
        name = idx[p:p + nl].decode('latin-1'); p += nl
        cs, us = struct.unpack_from('<2I', b, off)
        d = _inflate(b[off + 8:off + 4 + cs])
        assert len(d) == us == usize, (name, len(d), us, usize)
        files[name] = d
    return files


def parse_kv(data):
    d = {}
    for line in data.decode('latin-1').splitlines():
        if '=' in line:
            k, v = line.split('=', 1); d[k.strip().lower()] = v.strip()
    return d


if __name__ == '__main__':
    import os
    f = read_cfz(sys.argv[1]); out = sys.argv[2] if len(sys.argv) > 2 else None
    for n, d in f.items():
        if out:
            t = os.path.join(out, n); os.makedirs(os.path.dirname(t), exist_ok=True); open(t, 'wb').write(d)
    print(len(f), 'files', ('extracted to ' + out) if out else '')
