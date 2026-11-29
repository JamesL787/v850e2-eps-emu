"""Cycle-exact regression fingerprint: replay SEG from START for SECS (port image, plant on) and dump every CAN TX with
its cycle stamp, interrupt counts, final cycles/steps/pc and a hash of RAM. Two dumps must be identical after any
emulator change that is meant to be behaviour-neutral (speed work).
  python3 golden.py out.pkl [seg start secs image]   |   python3 golden.py --cmp a.pkl b.pkl"""
import _env, paths  # noqa: F401  (sys.path + data/out locations)
import sys, os, time, pickle, hashlib
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
if sys.argv[1] == "--cmp":
    a, b = (pickle.load(open(x, "rb")) for x in sys.argv[2:4])
    for k in ("final", "irq", "ram", "faults"):
        print(k, "SAME" if a[k] == b[k] else "DIFF %s vs %s" % (a[k], b[k]) if k != "ram" else "DIFF")
    ta, tb = a["tx"], b["tx"]; n = min(len(ta), len(tb)); d = next((i for i in range(n) if ta[i] != tb[i]), None)
    print("tx", len(ta), len(tb), "SAME" if d is None and len(ta) == len(tb) else "first diff at %s: %s vs %s" % (d, ta[d] if d is not None else "-", tb[d] if d is not None else "-"))
    print("wall %.1f s vs %.1f s -> speed-up %.2fx" % (a["wall"], b["wall"], a["wall"] / b["wall"]))
    sys.exit()
import run_m4
out = sys.argv[1]; seg = sys.argv[2] if len(sys.argv) > 2 else "seg9.pkl"; start = float(sys.argv[3]) if len(sys.argv) > 3 else 27.0
secs = float(sys.argv[4]) if len(sys.argv) > 4 else 6.0; img = sys.argv[5] if len(sys.argv) > 5 else "pilot_port"
t = time.time()
r, on_ms = run_m4.setup(paths.data(seg), 54.4, start, img)
import boot
faults = {}; r.hooks[boot.FAULT_FN[img]] = lambda c: faults.setdefault(c.s.r[6] & 0xFF, c.s.cycles); r.c.set_stops(list(r.hooks))
r.advance(secs, on_ms); wall = time.time() - t
ram = hashlib.sha256(bytes(r.c.read(a, 1) for a in range(0xFEDF0000, 0xFEE10000))).hexdigest()
pickle.dump({"tx": [(cy, cid, ext, d) for cy, cid, ext, d, m in r.p.fcn0.tx_log], "irq": dict(r.p.irq_count), "faults": faults,
             "final": (r.c.s.cycles, r.c.s.steps, r.c.s.pc), "ram": ram, "wall": wall}, open(out, "wb"))
print("wrote", out, "wall %.1f s for %.1f s emulated (%.1fx slower)" % (wall, secs, wall / secs), "faults", faults)
