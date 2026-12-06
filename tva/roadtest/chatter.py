"""Motor-torque chatter (emulator): what a hands-off driver feels as column-torque pulses is the EPS's fast motor-torque
content kicking the free rim. Per run, engaged + hands-off rows after T_MIN:
  hf_rms  : rms of motor torque band-passed 2-15 Hz (Nm)   (moving-average difference: 33 ms MA minus 250 ms MA)
  rev_s   : reversals of the band-passed torque with |amplitude| > 25 % of hf_rms... fixed 0.05 Nm floor, per second
  tm_rms  : overall motor torque rms (Nm)
ab.py runs: OUT.csv.motor.pkl (log rows rt, torque, iq, id, state at 1 ms; events from the route cache).
  chatter.py DIR [DIR ...]"""
import sys, glob, pickle, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
T_MIN = 4.5
def ma(x, n): return np.convolve(x, np.ones(n) / n, "same")
def score_series(t, tq, ok):
    dt = np.median(np.diff(t)); n1, n2 = max(1, int(0.033 / dt)), max(2, int(0.25 / dt))
    bp = ma(tq, n1) - ma(tq, n2); m = ok & (t > T_MIN)
    if m.sum() * dt < 3: return None
    hf = float(np.sqrt(np.mean(bp[m] ** 2)))
    s = np.sign(bp) * (np.abs(bp) > max(0.05, 0.25 * hf)); rev = 0; last = 0
    for k, v in zip(m, s):
        if not k: last = 0; continue
        if v != 0:
            if last and v != last: rev += 1
            last = v
    return dict(secs=round(float(m.sum() * dt), 1), hf_rms=round(hf, 3), rev_s=round(rev / (m.sum() * dt), 2), tm_rms=round(float(np.sqrt(np.mean(tq[m] ** 2))), 3))
def ab_run(pk):
    import replay
    d = pickle.load(open(pk, "rb")); L = np.array(d["log"]); st = d["start_s"]
    R = replay.load(d["route"]); tb = R["frames"][0][0]; ev = R.get("events") or []
    t = L[:, 0]; ok = np.ones_like(t, bool)
    cc = np.array([((e[0] - tb) / 1e9 - st, float(e[2])) for e in ev if e[1] == "cc"])
    if len(cc): ok &= np.interp(t, cc[:, 0], cc[:, 1]) > 0.99
    for x in [(e[0] - tb) / 1e9 - st for e in ev if e[1] == "cs" and e[2]]: ok &= np.abs(t - x) >= 0.5
    return score_series(t, L[:, 1], ok)
if __name__ == "__main__":
    for D in sys.argv[1:]:
        for pk in sorted(glob.glob(os.path.join(D, "*.motor.pkl"))):
            print("%-60s %s" % (os.path.basename(pk)[:60], ab_run(pk)))
