"""Negative tests for faultmon: each injects one fault class and must be flagged.
  python3 faultneg.py CASE      CASE = noplant | torque_sub | jump_erased | spin"""
import _env, paths  # noqa: F401  (sys.path + data/out locations)
import sys, os
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
case = sys.argv[1]
if case == "noplant": os.environ["V850_PLANT"] = "off"
import run_m4, faultmon
secs = {"noplant": 15.0, "torque_sub": 6.0}.get(case, 2.5)      # jump/spin at 2.0 s: 0.5 s >> watchdog-gap limit (~28 ms);
                                                             # runaway junk code runs ~160x slower than real time
IMG = os.environ.get("V850_IMG", "pilot_port")          # image name (suite passes the image under test)
r, on = run_m4.setup(paths.data("seg9.pkl"), 54.4, 27.0, IMG)
ERASED, SPIN = int(sys.argv[2], 16) if len(sys.argv) > 2 else 0, int(sys.argv[3], 16) if len(sys.argv) > 3 else 0
done = [False]
def inj(rr):
    on(rr); t = (rr.c.s.cycles - rr.c0) / 80e6
    if case == "torque_sub" and t > 3.0: rr.p.adc_dyn[12] = 0x4000              # sub sensor stuck far from the mirrored value
    if case in ("jump_erased", "spin") and t > 2.0 and not done[0]:
        rr.c.s.pc = ERASED if case == "jump_erased" else SPIN; done[0] = True
m = faultmon.FaultMon(r); r.advance(secs, m.wrap(inj)); m.finish()
v, bad = m.verdict(); print("%s: %s" % (case, v)); [print("   ", "t+%.3f %s %s %s" % e) for e in bad[:8]]
