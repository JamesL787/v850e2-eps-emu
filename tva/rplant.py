"""TVA steering plant, 1 mass on the handwheel-angle scale, identified from open-loop emulator replays
(plant.py with TVA_MOTOR=1 writes OUT.csv.motor.pkl: the electrical model's motor torque at 1 ms while the rotor follows
the car's recorded angle). Same structure as the Fx4 rplant (one mass):
    dw/dt = Ku*Tm(t-d) + Kt*T(t) - (ka0 + ka2*v^2)*theta - c*w - F*tanh(w/ws) - b0        [deg/s^2]
    Tm = emulated motor torque (Nm, MotorElectrical.torque), T = car torque sensor (0x18F bytes 0-1),
    theta/w = car 0x14A angle (0.1 deg units -> deg) and its rate, v = 0x158 speed (m/s).
Fit: equation error (linear least squares in Ku, Kt, ka0, ka2, c, F, b0) on a grid of d and ws, then each candidate is
scored by free simulation over 2 s windows (rate and angle error), the way the plant will be used closed loop.
  python3 tva/rplant.py fit LOG.motor.pkl ... [-- VALIDATION.motor.pkl ...]   -> writes rplant_fit.json in $V850_OUT (default ./out)
"""
import sys, os, json, pickle, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
OUT = os.environ.get("V850_OUT", os.path.join(os.getcwd(), "out"))
DT = 0.001
WIN = 2.0
LIN = ["Ku", "Kt", "ka0", "ka2", "c", "F", "b0"]


def load(path):
    import replay, plant
    D = pickle.load(open(path, "rb")); R = replay.load(D["route"]); s0 = D["start_s"]
    log = np.array(D["log"], float)                      # rt, torque, iq, id, state
    t = log[:, 0]
    ta, a = plant.series(R["frames"], 0x14A, 0, s0); tq_t, tq = plant.series(R["frames"], 0x18F, 0, s0)
    F = R["frames"]; tb = F[0][0]
    sp = np.array([((tm - tb) / 1e9 - s0, int.from_bytes(d[0:2], "big") * 0.01 / 3.6) for tm, ad, d in F if ad == 0x158])
    ang = np.interp(t, ta, np.array(a, float) * 0.1)
    # rate / acceleration of the car angle: 0.1 deg steps at 100 Hz -> smooth with a 40 ms centred moving average twice
    k = np.ones(41) / 41.0
    sm = np.convolve(np.convolve(ang, k, "same"), k, "same")
    w = np.gradient(sm, DT); acc = np.gradient(np.convolve(w, k, "same"), DT)
    # hands-off fits: RP_TMIN (s, default 0.5; use ~6 for LKAS windows: active from ~5 s) and RP_TLIM (|driver torque|)
    T = np.interp(t, tq_t, np.array(tq, float)); v = np.interp(t, sp[:, 0], sp[:, 1])
    ok = np.isin(log[:, 4], (4, 5)) & (t > float(os.environ.get("RP_TMIN", "0.5")))
    if R.get("events"):
        # openpilot's own flags (carControl / carState schema of an angle-control openpilot branch):
        # use samples with carControl.latActive and no carState.steeringPressed within +-0.5 s
        ev = R["events"]
        cc = np.array([((e[0] - tb) / 1e9 - s0, e[2]) for e in ev if e[1] == "cc"], float)
        pr = np.array([(e[0] - tb) / 1e9 - s0 for e in ev if e[1] == "cs" and e[2]], float)
        if len(cc): ok &= np.interp(t, cc[:, 0], cc[:, 1]) > 0.99
        if len(pr):
            near = np.zeros_like(ok)
            for x in pr: near |= np.abs(t - x) < 0.5
            ok &= ~near
    elif os.environ.get("RP_TLIM"): ok &= np.abs(T) < float(os.environ["RP_TLIM"])
    ok[:100] = False; ok[-100:] = False
    return dict(t=t, Tm=log[:, 1], T=T, ang=ang, w=w, acc=acc, v=v, ok=ok, name=os.path.basename(path))


def regress(S, d, ws):
    rows, ys = [], []
    for s in S:
        n = int(round(d / DT)); Tm = np.roll(s["Tm"], n); Tm[:n] = s["Tm"][0]
        m = s["ok"].copy(); m[:n] = False
        X = np.stack([Tm, s["T"], -s["ang"], -s["v"] ** 2 * s["ang"], -s["w"], -np.tanh(s["w"] / ws), -np.ones_like(Tm)], 1)
        rows.append(X[m]); ys.append(s["acc"][m])
    X = np.concatenate(rows); y = np.concatenate(ys)
    sc = np.abs(X).max(0) + 1e-9
    coef, *_ = np.linalg.lstsq(X / sc, y, rcond=None)
    return dict(zip(LIN, coef / sc), d=d, ws=ws)


def simulate(p, s, a0, n):
    ds = int(round(p["d"] / DT)); th = s["ang"][a0]; w = s["w"][a0]; out = np.empty((n, 2))
    for i in range(n):
        k = a0 + i; v = s["v"][k]
        acc = (p["Ku"] * s["Tm"][max(0, k - ds)] + p["Kt"] * s["T"][k] - (p["ka0"] + p["ka2"] * v * v) * th
               - p["F"] * np.tanh(w / p["ws"]) - p["b0"])
        w = (w + DT * acc) / (1 + DT * max(p["c"], 0.0)); th += DT * w; out[i] = (th, w)
    return out


def score(p, S):
    n = int(WIN / DT); ea, ew, aa, aw = [], [], [], []
    for s in S:
        for a0 in range(200, len(s["t"]) - n - 100, 1000):
            if not s["ok"][a0:a0 + n].all(): continue
            sim = simulate(p, s, a0, n)
            ea.append(np.sqrt(np.mean((sim[:, 0] - s["ang"][a0:a0 + n]) ** 2))); ew.append(np.sqrt(np.mean((sim[:, 1] - s["w"][a0:a0 + n]) ** 2)))
            aa.append(np.std(s["ang"][a0:a0 + n])); aw.append(np.std(s["w"][a0:a0 + n]))
    if not ea: return dict(n=0)
    return dict(n=len(ea), angle_rms=float(np.mean(ea)), rate_rms=float(np.mean(ew)), angle_sd=float(np.mean(aa)), rate_sd=float(np.mean(aw)))


def windows(S, step=1000):
    n = int(WIN / DT); W = {k: [] for k in ("Tm", "T", "ang", "w", "v")}
    for s in S:
        for a0 in range(200, len(s["t"]) - n - 100, step):
            if not s["ok"][a0 - 100:a0 + n].all(): continue
            for k in W: W[k].append(s[k][a0 - 100:a0 + n])           # 100 ms history for the delay
    return {k: np.array(x) for k, x in W.items()}


def sim_vec(p, W, pre=100):
    ds = int(round(p["d"] / DT)); N = W["Tm"].shape[1] - pre
    th = W["ang"][:, pre].copy(); w = W["w"][:, pre].copy(); oa = np.empty((th.size, N)); ow = np.empty_like(oa)
    c = max(p["c"], 0.0); ws = max(p["ws"], 0.05); F = max(p["F"], 0.0)
    for i in range(N):
        k = pre + i; v = W["v"][:, k]
        acc = p["Ku"] * W["Tm"][:, k - ds] + p["Kt"] * W["T"][:, k] - (p["ka0"] + p["ka2"] * v * v) * th - F * np.tanh(w / ws) - p["b0"]
        w = (w + DT * acc) / (1 + DT * c); th = th + DT * w; oa[:, i] = th; ow[:, i] = w
    return oa, ow


def cost(p, W, pre=100):
    oa, ow = sim_vec(p, W, pre)
    ea = np.sqrt(np.mean((oa - W["ang"][:, pre:]) ** 2, 1)); ew = np.sqrt(np.mean((ow - W["w"][:, pre:]) ** 2, 1))
    return float(np.mean(ea) + 0.5 * np.mean(ew)), float(np.mean(ea)), float(np.mean(ew))


def nelder_mead(f, x0, step, iters=400):
    n = len(x0); pts = [np.array(x0, float)] + [np.array(x0, float) + np.eye(n)[i] * step[i] for i in range(n)]
    val = [f(x) for x in pts]
    for it in range(iters):
        o = np.argsort(val); pts = [pts[i] for i in o]; val = [val[i] for i in o]
        cen = np.mean(pts[:-1], 0); xr = cen + (cen - pts[-1]); fr = f(xr)
        if fr < val[0]:
            xe = cen + 2 * (cen - pts[-1]); fe = f(xe)
            pts[-1], val[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < val[-2]: pts[-1], val[-1] = xr, fr
        else:
            xc = cen + 0.5 * (pts[-1] - cen); fc = f(xc)
            if fc < val[-1]: pts[-1], val[-1] = xc, fc
            else:
                pts = [pts[0]] + [pts[0] + 0.5 * (x - pts[0]) for x in pts[1:]]; val = [val[0]] + [f(x) for x in pts[1:]]
    i = int(np.argmin(val)); return pts[i], val[i]


ON = ["Ku", "Kt", "ka0", "ka2", "c", "F", "ws", "b0", "d"]
def fit_oe(S, V, p0):
    W = windows(S, 700); WV = windows(V, 1000) if V else None
    x0 = [p0[k] for k in ON]; step = [max(abs(v) * 0.3, s) for v, s in zip(x0, (2, .005, .5, .002, 2, 5, 1, 2, .01))]
    def f(x):
        p = dict(zip(ON, x)); p["d"] = min(max(p["d"], 0.0), 0.08)
        return cost(p, W)[0]
    x, v = nelder_mead(f, x0, step, int(os.environ.get("RP_ITERS", "300")))
    p = dict(zip(ON, map(float, x))); p["d"] = min(max(p["d"], 0.0), 0.08); p["c"] = max(p["c"], 0.0); p["F"] = max(p["F"], 0.0); p["ws"] = max(p["ws"], 0.05)
    print("OE FIT", {k: round(v, 5) for k, v in p.items()})
    print("train: cost %.2f angle_rms %.2f rate_rms %.2f  (windows %d, angle sd %.2f, rate sd %.2f)" % (
        *cost(p, W), W["ang"].shape[0], float(np.mean(np.std(W["ang"], 1))), float(np.mean(np.std(W["w"], 1)))))
    if WV is not None and WV["ang"].size:
        print("valid: cost %.2f angle_rms %.2f rate_rms %.2f  (windows %d, angle sd %.2f, rate sd %.2f)" % (
            *cost(p, WV), WV["ang"].shape[0], float(np.mean(np.std(WV["ang"], 1))), float(np.mean(np.std(WV["w"], 1)))))
    return p


# ---- first-order (quasi-static, damping-dominated) hands-off model, 12-04: on LKAS windows of an angle firmware the motor torque
# correlates with steering RATE (+0.3..0.5) and not with acceleration (~0), so inertia is negligible:
#     w = a*Tm(t-d) + kt*T - (k0 + k2*v^2)*theta - b0          (all per unit damping; deg/s)
F1 = ["a", "kt", "k0", "k2", "b0"]
def regress1(S, d):
    rows, ys = [], []
    for s in S:
        n = int(round(d / DT)); Tm = np.roll(s["Tm"], n); Tm[:n] = s["Tm"][0]; m = s["ok"].copy(); m[:n] = False
        X = np.stack([Tm, s["T"], -s["ang"], -s["v"] ** 2 * s["ang"], -np.ones_like(Tm)], 1)
        rows.append(X[m]); ys.append(s["w"][m])
    X = np.concatenate(rows); y = np.concatenate(ys); sc = np.abs(X).max(0) + 1e-9
    coef, *_ = np.linalg.lstsq(X / sc, y, rcond=None)
    return dict(zip(F1, coef / sc), d=d)

def sim1(p, W, pre=100):
    ds = int(round(p["d"] / DT)); N = W["Tm"].shape[1] - pre; th = W["ang"][:, pre].copy(); oa = np.empty((th.size, N))
    for i in range(N):
        k = pre + i; v = W["v"][:, k]
        w = p["a"] * W["Tm"][:, k - ds] + p["kt"] * W["T"][:, k] - (p["k0"] + p["k2"] * v * v) * th - p["b0"]
        th = th + DT * w; oa[:, i] = th
    return oa

def cost1(p, W, pre=100):
    oa = sim1(p, W, pre); return float(np.mean(np.sqrt(np.mean((oa - W["ang"][:, pre:]) ** 2, 1))))

def fit1(S, V):
    W = windows(S, 700); WV = windows(V, 1000) if V else None
    best = None
    for d in (0.0, 0.01, 0.02, 0.04, 0.08):
        p = regress1(S, d); c = cost1(p, W)
        print("LS d %.2f  %s  angle_rms %.3f" % (d, {k: round(float(v), 4) for k, v in p.items() if k != "d"}, c))
        if best is None or c < best[1]: best = (p, c)
    p0 = best[0]; x0 = [p0[k] for k in F1] + [p0["d"]]
    step = [max(abs(v) * 0.3, 1e-3) for v in x0[:-1]] + [0.01]
    f = lambda x: cost1(dict(zip(F1 + ["d"], list(x[:-1]) + [min(max(x[-1], 0.0), 0.1)])), W)
    x, v = nelder_mead(f, x0, step, int(os.environ.get("RP_ITERS", "250")))
    p = dict(zip(F1 + ["d"], map(float, x))); p["d"] = min(max(p["d"], 0.0), 0.1)
    sd = float(np.mean(np.std(W["ang"], 1)))
    print("FIT1", {k: round(v, 5) for k, v in p.items()})
    print("train: angle_rms %.3f deg (windows %d, angle sd %.3f deg)" % (cost1(p, W), W["ang"].shape[0], sd))
    if WV is not None and WV["ang"].size:
        print("valid: angle_rms %.3f deg (windows %d, angle sd %.3f deg)" % (cost1(p, WV), WV["ang"].shape[0], float(np.mean(np.std(WV["ang"], 1)))))
    json.dump(dict(p, model="first_order"), open(os.path.join(os.makedirs(OUT, exist_ok=True) or OUT, "rplant_fit1.json"), "w"), indent=1)
    return p


def main():
    if len(sys.argv) >= 3 and sys.argv[1] == "fit1":
        args = sys.argv[2:]; tr = args[:args.index("--")] if "--" in args else args; va = args[args.index("--") + 1:] if "--" in args else []
        fit1([load(x) for x in tr], [load(x) for x in va]); return
    if len(sys.argv) < 3 or sys.argv[1] != "fit": print(__doc__); return
    args = sys.argv[2:]; tr = args[:args.index("--")] if "--" in args else args; va = args[args.index("--") + 1:] if "--" in args else []
    S = [load(x) for x in tr]; V = [load(x) for x in va]
    best = None
    for d in (0.0, 0.005, 0.01, 0.02, 0.04):
        for ws in (1.0, 3.0, 10.0, 30.0):
            p = regress(S, d, ws)
            if p["Ku"] <= 0 or p["c"] < 0: continue
            sc = score(p, S)
            if sc.get("n") and (best is None or sc["rate_rms"] < best[1]["rate_rms"]): best = (p, sc)
            print("d %.3f ws %4.1f  Ku %8.2f Kt %7.4f ka0 %6.2f ka2 %7.4f c %6.2f F %7.2f b0 %6.2f | %s" % (
                d, ws, p["Ku"], p["Kt"], p["ka0"], p["ka2"], p["c"], p["F"], p["b0"], sc))
    p, sc = best
    p = fit_oe(S, V, dict(p, c=max(p["c"], 5.0), F=abs(p["F"]) + 5.0, ws=max(p["ws"], 2.0)))
    sc = score(p, S)
    print("BEST", {k: round(float(x), 5) for k, x in p.items()}, "train", sc)
    if V: print("VALIDATION", score(p, V))
    json.dump({k: float(x) for k, x in p.items()}, open(os.path.join(os.makedirs(OUT, exist_ok=True) or OUT, "rplant_fit.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
