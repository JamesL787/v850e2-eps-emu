"""fault log for the TVA emulator: hooks the fault report FUN_16DE6(id r6, ?, fail r8, active r9) (decompiled 12-03:
fail != 0 sets status bits 0x402 in gp-0x18CE[id], fail == 0 heals); KFC names at 0xB9A8C in id order
  python3 tva/faults.py [ROUTE_rlog.bz2] [secs]"""
import os, sys, collections
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import tvaboot as t, replay
SETTER = 0x16DE6
def names():
    b = open(t.code_path(), "rb").read(); a = 0xB9A8C; out = []
    while len(out) < 0x80:
        e = b.index(b"\0", a); s = b[a:e]
        if s: out.append(s.decode(errors="replace"))
        a = e + 1
    return out
NAMES = None   # read from your image on first use (the names live in the firmware, not in this repository)
def kfc(i):
    global NAMES
    if NAMES is None: NAMES = names()
    return NAMES[i - 1] if 1 <= i <= len(NAMES) else "?"
def run(route=None, secs=2.0):
    c, p, ram = t.make(); log = collections.OrderedDict(); last = {}; npass = collections.Counter(); nfail = collections.Counter()
    def hook(cpu):
        i = cpu.s.r[6] & 0xFFFF; fail = cpu.s.r[8] & 0xFF; act = cpu.s.r[9] & 0xFF
        if act:
            last[i] = (fail, cpu.s.cycles / t.CPU_HZ); (nfail if fail else npass)[i] += 1
        if fail and act and i not in log: log[i] = (cpu.s.cycles / t.CPU_HZ, cpu.s.r[31])
        return None
    if route:
        R = replay.load(route); rp = replay.Replay(p, R["frames"], 0.0, secs); p.timers.append(rp)
    while c.s.cycles < secs * t.CPU_HZ:
        st, _ = t.run(c, 2e6, p, hooks={SETTER: hook})
        if st not in (2, 12): print("STOP", c.status_str()); break
    print("state gp-0x67FA=%d after %.2f s" % (c.read(t.GP - 0x67FA, 1), c.s.cycles / t.CPU_HZ))
    st = lambda i: c.read(t.GP - 0x18CE + 2 * i, 2)
    print("failed (first report):")
    for i, (tm, lp) in log.items(): print("  %.3f s  id 0x%02x %-26s caller %08x  status now %04x" % (tm, i, kfc(i), lp, st(i)))
    print("LIVE now (last active report = fail):", [(hex(i), kfc(i), nfail[i], npass[i]) for i, (f, tm) in sorted(last.items()) if f])
    print("ids with status bit 0x400 set at the end:", [(hex(i), kfc(i)) for i in range(1, 0x80) if st(i) & 0x400])
    return c, p, log
if __name__ == "__main__":
    run(sys.argv[1] if len(sys.argv) > 1 else None, float(sys.argv[2]) if len(sys.argv) > 2 else 2.0)
