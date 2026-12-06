"""address -> peripheral.register name from a CMSIS-SVD description of the Px4 (not shipped: point $TVA_SVD at your own
file, e.g. one built from the HW manual). Without it name() returns None and traces show raw addresses."""
import os, xml.etree.ElementTree as ET, bisect
HERE = os.path.dirname(os.path.abspath(__file__))
_regs = None
def load():
    global _regs
    if _regs is not None: return _regs
    f = os.environ.get("TVA_SVD")
    if not f or not os.path.exists(f):
        _regs = []; return _regs
    t = ET.parse(f).getroot(); out = []
    periphs = {p.findtext("name"): p for p in t.iter("peripheral")}
    for p in t.iter("peripheral"):
        base = int(p.findtext("baseAddress"), 0); name = p.findtext("name")
        src = periphs.get(p.get("derivedFrom")) if p.get("derivedFrom") else p
        for r in src.iter("register"):
            off = int(r.findtext("addressOffset"), 0); sz = int(r.findtext("size") or "32", 0) // 8
            out.append((base + off, sz, "%s.%s" % (name, r.findtext("name"))))
    out.sort(); _regs = out; return out
def name(a):
    r = load(); i = bisect.bisect_right(r, (a, 99, "~")) - 1
    if i >= 0 and r[i][0] <= a < r[i][0] + max(1, r[i][1]): return r[i][2] + ("" if r[i][0] == a else "+%d" % (a - r[i][0]))
    return None
if __name__ == "__main__":
    import sys; print(len(load()), "registers"); [print(hex(int(x, 16)), name(int(x, 16))) for x in sys.argv[1:]]
