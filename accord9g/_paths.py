"""Run-time inputs for accord9g/ (all are YOUR files; nothing proprietary ships in this repo).
  A9G_BOOT   plain boot/loader flash of a 39980 EPS board (uPD70F3413): boot block 0x0-0x17FF, loader 0x38000+, ID block 0x3A000
  A9G_APP    plain (decoded) 9th-gen Accord EPS application image, flat, the app range 0x1800-0x38000 is used
  A9G_IMAGE  optional: a composite image already built with mkemu.py (skips A9G_BOOT/A9G_APP)
  V850_OUT   output dir (composite image cache, run outputs); default ./out"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'v850emu'))
OUT = os.environ.get('V850_OUT', os.path.join(os.getcwd(), 'out'))
def need(k):
    v = os.environ.get(k)
    if not v: raise SystemExit('set %s (see accord9g/README.md)' % k)
    return os.path.expanduser(v)
def out(name):
    os.makedirs(OUT, exist_ok=True); return os.path.join(OUT, name)
def image():
    """composite boot+app image path; built once from A9G_BOOT + A9G_APP when A9G_IMAGE is not set"""
    if os.environ.get('A9G_IMAGE'): return os.path.expanduser(os.environ['A9G_IMAGE'])
    import mkemu
    p = out('a9g_composite_%08x.bin' % (hash((need('A9G_BOOT'), need('A9G_APP'))) & 0xFFFFFFFF))
    if not os.path.exists(p): open(p, 'wb').write(mkemu.build(need('A9G_APP')))
    return p
