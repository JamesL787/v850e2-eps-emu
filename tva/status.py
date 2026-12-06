"""print TVA EPS internal status after a replay: python3 tva/status.py ROUTE secs"""
import sys, os, collections
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import tvaboot as t, replay, faults
def show(c, p):
    G = t.GP
    ev = []
    for i in range(0x32):
        kid = c.read(t.TP - 0x55E8 + 2 * i, 2); s = c.read(G - 0x9C0 + 12 * i, 1)
        if kid and s not in (0, 255): ev.append((i, faults.kfc(kid), s))
    m = c.read(G - 0x18D0, 4) | c.read(G - 0x18D4, 4)
    act = [(hex(i), faults.kfc(i)) for i in range(1, 0x80) if c.read(G - 0x18CE + 2 * i, 2) & 0x400]
    print("state %d  class mask %08x  events not passed %s" % (c.read(G - 0x67FA, 1), m, ev))
    print("fault status 0x400 set:", act)
if __name__ == "__main__":
    secs = float(sys.argv[2]); c, p, rp, R, t0 = replay.start(sys.argv[1], secs)
    print("uds clear", [[x.hex() for x in r] for r in getattr(p, "uds_clear", ())])
    while c.s.cycles < (secs + t0) * t.CPU_HZ: t.run(c, 2e6, p)
    show(c, p)
