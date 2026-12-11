"""Smoke boot for the 39980 (uPD70F3413, V850ES/FG2) EPS: T0A chip dump (boot block + ID area), optionally with a
T2F app laid over 0x1800-0x38000 (the rwd range). Permissive peripheral stub: logs every access, reads return 0.
V850ES has a 26-bit space: 0xFFFFxxxx aliases 0x03FFxxxx; RAM is served for both forms from one buffer."""
import sys, os, collections
import _paths
import v850
DUMP = _paths.need('A9G_BOOT')
RAM_LO, RAM_HI = 0x03FF0000, 0x03FFF000
def image(app):
    img = bytearray(open(DUMP, 'rb').read())
    if app:
        a = open(app, 'rb').read(); img[0x1800:0x38000] = a[0x1800:0x38000]
    return bytes(img)
def run(app, maxs, trace_app_entry=True):
    c = v850.CPU(strict=True)
    c.add_region(0, image(app), readonly=True)
    ram = bytearray(RAM_HI - RAM_LO)
    acc = collections.Counter(); order = []
    def periph(a, n, w, v):
        a26 = a & 0x03FFFFFF
        if RAM_LO <= a26 < RAM_HI:
            o = a26 - RAM_LO
            if w: ram[o:o + n] = (v & ((1 << 8 * n) - 1)).to_bytes(n, 'little'); return 0
            return int.from_bytes(ram[o:o + n], 'little')
        k = (a26, n, 'W' if w else 'R')
        if k not in acc: order.append((k, c.s.pc))
        acc[k] += 1
        return 0
    c.set_periph(periph)
    c.s.pc = 0
    pcs = collections.Counter(); first_app = None; done = 0; chunk = 1
    # single-step until the first PC >= 0x1800 (boot -> app handoff), then run in chunks
    while done < maxs:
        if first_app is None:
            st = c.step(); done += 1
            if c.s.pc >= 0x1800 and c.s.pc < 0x40000: first_app = (c.s.pc, c.s.steps, c.s.r[31])
        else:
            st = c.run(20000); done += 20000; pcs[c.s.pc & ~0xF] += 1
        if st not in (0, 2): break
    print('  status:', c.status_str(), 'pc %08x steps %d cycles %d' % (c.s.pc, c.s.steps, c.s.cycles))
    print('  first app pc:', 'none' if not first_app else '%05x at step %d (lp %08x)' % first_app)
    print('  psw %08x sp %08x gp %08x ep %08x lp %08x' % (c.psw, c.s.r[3], c.s.r[4], c.s.r[30], c.s.r[31]))
    print('  pc buckets:', [('%05x' % p, n) for p, n in pcs.most_common(6)])
    print('  peripheral accesses: %d distinct' % len(acc))
    for (a, n, rw), pc in order[:40]: print('    %08x %d %s x%-7d first@%05x' % (a, n, rw, acc[(a, n, rw)], pc))
    return c
if __name__ == '__main__':
    app = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] != '-' else None
    run(app, int(sys.argv[2]) if len(sys.argv) > 2 else 3_000_000)
