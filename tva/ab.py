"""A/B harness: run several TVA firmware images CLOSED LOOP on the same route windows with the same plant and score
them side by side. Each run = tvaboot cold boot + MotorElectrical + plant.ClosedPlant (fitted with rplant.py on your
own drives, see README "closed-loop plant"), driven by the route's recorded openpilot 0xE4 frames and
driver-torque-sensor values.

  python3 tva/ab.py --img ref=/path/ref.code.bin --img new=/path/new.code.bin \
      [--plant tva/rplant_fit5.json] [--win ROUTE:START:SECS ...] [--wins wins.json] [--jobs 4] [--out DIR]

Windows are yours: --win (repeatable) or --wins / $TVA_AB_WINS, a JSON list of [route_stem_or_path, start_s, secs].
A route stem is looked up as $TVA_RLOGS/*<stem>--rlog.*; a path is used as is. There are no built-in windows.
Metrics per image x window, over t > TVA_CL_T0 + 0.5 s, engaged (carControl.latActive) and no
carState.steeringPressed within +-0.5 s:
  trk_rms / trk_max : sim angle vs openpilot's angle target (deg; target = -actuators.steeringAngleDeg, the sign the
                      car follows on this harness)
  lag_ms            : delay maximising corr(target, sim angle)
  car_rms           : sim angle vs the car's 0x14A (only meaningful for the image the car actually ran on that drive)
  tm_rms / tm_max   : motor torque (Nm), iq_max (A)
  state / faults    : final EPS state and fault-status line from the run (status.show)
The plant is the same for every image, so differences come from the firmware alone. Images whose 0xE4 interface
is TORQUE (a stock image) get the angle target bytes as a torque request -> their tracking numbers are not comparable
(flagged 'torque-iface'; list such image names with --torque NAME or $TVA_TORQUE_IFACE=name1,name2); a stock
comparison needs an openpilot torque controller in the loop (not modelled).
"""
import os, sys, json, pickle, argparse, subprocess, glob
import numpy as np
from concurrent.futures import ThreadPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__))

RLOGS = os.environ.get("TVA_RLOGS", "")
DEFAULT_WINS = []   # no built-in windows: supply your own (--win / --wins / $TVA_AB_WINS)
TORQUE_IFACE = tuple(x for x in os.environ.get("TVA_TORQUE_IFACE", "").split(",") if x)


def worker(route, secs, start, out):
    """one closed-loop run (subprocess): plant.main + status line, pickles the motor log next to `out`"""
    os.environ["TVA_MOTOR"] = "1"; os.environ["TVA_CLOSED"] = "1"
    sys.path.insert(0, HERE)
    import plant, status
    sys.argv = ["plant.py", route, str(secs), str(start), out]
    c, p, rows = plant.main()
    status.show(c, p)


def score(out, cl_t0):
    sys.path.insert(0, HERE)
    import replay
    d = pickle.load(open(out + ".motor.pkl", "rb"))
    C = np.array(d["closed"]); L = np.array(d["log"]); st = d["start_s"]
    R = replay.load(d["route"]); tb = R["frames"][0][0]; ev = R.get("events") or []
    cc = np.array([((e[0] - tb) / 1e9 - st, -e[3], float(e[2])) for e in ev if e[1] == "cc"])
    pr = np.array([(e[0] - tb) / 1e9 - st for e in ev if e[1] == "cs" and e[2]])
    m = C[:, 0] > cl_t0 + 0.5; t = C[m, 0]; sim = C[m, 1]; car = C[m, 2]
    ok = np.interp(t, cc[:, 0], cc[:, 2]) > 0.99 if len(cc) else np.ones_like(t, bool)
    for x in pr: ok &= np.abs(t - x) >= 0.5
    tgt = np.interp(t, cc[:, 0], cc[:, 1]) if len(cc) else np.full_like(t, np.nan)
    lm = L[:, 0] > cl_t0 + 0.5
    res = dict(n_s=round(ok.sum() / 1000.0, 1))
    if ok.sum() > 500:
        e = sim[ok] - tgt[ok]; ec = sim[ok] - car[ok]
        best = max(range(0, 400, 10), key=lambda k: np.corrcoef(tgt[ok][:len(tgt[ok]) - k] if k else tgt[ok], sim[ok][k:])[0, 1])
        res.update(trk_rms=float(np.sqrt(np.mean(e ** 2))), trk_max=float(np.abs(e).max()), lag_ms=best,
                   car_rms=float(np.sqrt(np.mean(ec ** 2))), car_sd=float(car[ok].std()))
    res.update(tm_rms=float(np.sqrt(np.mean(L[lm, 1] ** 2))), tm_max=float(np.abs(L[lm, 1]).max()), iq_max=float(np.abs(L[lm, 2]).max()))
    txt = open(out[:-4] + ".txt").read().splitlines()
    res["state"] = next((l.split()[1] for l in txt if l.startswith("state ")), "?")
    res["faults"] = next((l.split("set:")[1].strip() for l in txt if l.startswith("fault status")), "")
    res["stop"] = any(l.startswith("STOP") for l in txt)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--img", action="append", required=True, help="name=path/to/image.code.bin")
    ap.add_argument("--plant", default=os.path.join(HERE, "rplant_fit5.json"))
    ap.add_argument("--win", action="append", help="ROUTE_STEM_OR_PATH:START:SECS")
    ap.add_argument("--wins", default=os.environ.get("TVA_AB_WINS"), help="JSON file: [[route, start_s, secs], ...]")
    ap.add_argument("--torque", action="append", default=list(TORQUE_IFACE), help="image NAME with a torque 0xE4 interface")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", default=os.path.join(os.environ.get("V850_OUT", os.path.join(os.getcwd(), "out")), "tva_ab"))
    ap.add_argument("--env", action="append", default=[], help="extra KEY=VAL for every run")
    a = ap.parse_args()
    imgs = dict(x.split("=", 1) for x in a.img)
    wins = [tuple(w.rsplit(":", 2)) for w in a.win or []]
    if a.wins: wins += [tuple(w) for w in json.load(open(a.wins))]
    wins = wins or DEFAULT_WINS
    if not wins: sys.exit("no windows: pass --win ROUTE:START:SECS or --wins FILE.json (see docstring)")
    def path(stem):
        if os.path.exists(stem): return stem
        g = glob.glob(os.path.join(RLOGS, "*" + stem + "--rlog.*"))
        if not g: sys.exit("rlog for %s not found (set TVA_RLOGS)" % stem)
        return g[0]
    os.makedirs(a.out, exist_ok=True)
    cl_t0 = float(os.environ.get("TVA_CL_T0", "6.0"))
    jobs = []
    for name, img in imgs.items():
        for stem, start, secs in wins:
            tag = "%s__%s_%s" % (name, os.path.basename(str(stem)).split("--rlog")[0].replace("--", "_"), start)
            jobs.append((name, img, path(stem), float(secs), float(start), os.path.join(a.out, tag + ".csv")))
    def run(j):
        name, img, route, secs, start, out = j
        env = dict(os.environ, TVA_CODE=os.path.abspath(img), TVA_PLANT_JSON=os.path.abspath(a.plant))
        env.update(dict(x.split("=", 1) for x in a.env))
        with open(out[:-4] + ".txt", "w") as f:
            subprocess.run([sys.executable, os.path.abspath(__file__), "--worker", route, str(secs), str(start), out],
                           stdout=f, stderr=subprocess.STDOUT, env=env, cwd=HERE)
        try: r = score(out, cl_t0)
        except Exception as e: r = dict(error=repr(e))
        r.update(img=name, win=os.path.basename(route).split("--rlog")[0], torque_iface=name in a.torque)
        print("done %-8s %s" % (name, r["win"]), flush=True)
        return r
    with ThreadPoolExecutor(a.jobs) as ex: rows = list(ex.map(run, jobs))
    json.dump(rows, open(os.path.join(a.out, "ab.json"), "w"), indent=1)
    cols = ["trk_rms", "trk_max", "lag_ms", "car_rms", "tm_rms", "tm_max", "iq_max"]
    print("\n%-34s %-8s %5s " % ("window", "image", "n_s") + " ".join("%8s" % c for c in cols) + "  state faults")
    for r in sorted(rows, key=lambda r: (r["win"], r["img"])):
        flag = " torque-iface" if r.get("torque_iface") else ""
        print("%-34s %-8s %5s " % (r["win"][-34:], r["img"], r.get("n_s", "-")) +
              " ".join("%8s" % ("%.2f" % r[c] if isinstance(r.get(c), float) else r.get(c, "-")) for c in cols) +
              "  %s %s%s%s" % (r.get("state"), r.get("faults", ""), flag, " STOP" if r.get("stop") else "") + (" ERR " + r["error"] if "error" in r else ""))
    print("\nmeans over windows:")
    for name in imgs:
        R = [r for r in rows if r["img"] == name and "trk_rms" in r]
        if R: print("  %-8s trk_rms %.2f  trk_max %.2f  lag %.0f ms  car_rms %.2f  tm_rms %.3f  (n %d)" % (name, *(np.mean([r[c] for r in R]) for c in ("trk_rms", "trk_max", "lag_ms", "car_rms", "tm_rms")), len(R)))


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--worker":
        worker(sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), sys.argv[5])
    else:
        main()
