"""CAN RX replay for the TVA emulator: every bus-1 frame of a real recorded drive that the EPS does not send itself is
injected into FCN0 at its logged time; the emulated EPS TX is compared with the car's.
  python3 tva/replay.py ROUTE_rlog.bz2 [secs] [start_s]
ROUTE is an openpilot rlog (read once through an openpilot checkout: $OPENPILOT = its path, $OPENPILOT_PYTHON = its
interpreter, default $OPENPILOT/.venv/bin/python) or an already extracted .pkl ({"frames", "meta", "events"}).
Extracted routes are cached as $TVA_CACHE/<name>.pkl (default $V850_OUT/tva_cache or ./out/tva_cache)."""
import os, sys, pickle, collections, subprocess
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import tvaboot as t
EPS_TX = {0x18F, 0x1AB, 0x14A, 0x32E, 0x660, 0x64D}      # EPS-transmitted IDs (car bus 1 + emulator TX set)
BUS = 1
OPENPILOT = os.environ.get("OPENPILOT", "")
CACHE = os.environ.get("TVA_CACHE") or os.path.join(os.environ.get("V850_OUT", os.path.join(os.getcwd(), "out")), "tva_cache")
EXTRACT = r'''
import sys, pickle
sys.path.insert(0, sys.argv[3])
from openpilot.tools.lib.logreader import LogReader
out = []; meta = {}; sent = []; on_bus = set(); ev = []
for m in LogReader(sys.argv[1]):
    try: w = m.which()
    except Exception: continue
    if w == "can":
        t = m.logMonoTime
        for c in m.can:
            if c.src == %d: out.append((t, c.address, bytes(c.dat))); on_bus.add(c.address)
            elif c.src == 128 + %d: sent.append((t, c.address, bytes(c.dat)))   # openpilot TX echo on that bus
    elif w == "carState":
        cs = m.carState; ev.append((m.logMonoTime, "cs", bool(cs.steeringPressed), float(cs.steeringTorque), float(cs.steeringAngleDeg), float(cs.vEgo)))
    elif w == "carControl":
        cc = m.carControl; ev.append((m.logMonoTime, "cc", bool(cc.latActive), float(cc.actuators.steeringAngleDeg), float(cc.actuators.torque)))
    elif w == "initData" and "init" not in meta:
        meta["init"] = {"branch": m.initData.gitBranch, "commit": m.initData.gitCommit, "remote": m.initData.gitRemote}
    elif w == "carParams" and "fp" not in meta:
        cp = m.carParams; meta.update({"fp": cp.carFingerprint, "eps": [bytes(x.fwVersion) for x in cp.carFw if str(x.ecu) == "eps"], "steerControlType": str(cp.steerControlType)})
# frames openpilot transmitted on the EPS bus (0xE4 on comma 3X harness cars) reach the EPS but are logged only as TX
# echoes (src 128 + bus); add them for ids never seen as received frames on that bus (no double injection)
out += [f for f in sent if f[1] not in on_bus]; out.sort(key=lambda f: f[0])
pickle.dump({"frames": out, "meta": meta, "events": ev}, open(sys.argv[2], "wb"))
''' % (BUS, BUS)


def load(route):
    if route.endswith(".pkl"):
        return pickle.load(open(route, "rb"))
    os.makedirs(CACHE, exist_ok=True)
    pk = os.path.join(CACHE, os.path.basename(route).split(".")[0] + ".pkl")
    if not os.path.exists(pk):
        if not OPENPILOT or not os.path.isdir(OPENPILOT):
            raise SystemExit("set OPENPILOT to an openpilot checkout to read %s (or pass an extracted .pkl)" % route)
        py = os.environ.get("OPENPILOT_PYTHON") or os.path.join(OPENPILOT, ".venv", "bin", "python")
        subprocess.check_call([py, "-c", EXTRACT, route, pk, OPENPILOT], cwd=OPENPILOT, stderr=subprocess.DEVNULL)
    return pickle.load(open(pk, "rb"))


class Replay(t.Periodic):
    """event source for tvaboot.run: injects route frames at (route time - start) + T0 emulated seconds"""
    def __init__(self, p, frames, start_s=0.0, secs=None, t0=0.0):
        super().__init__(p); self.T0 = t0
        tb = frames[0][0]
        self.q = [((tm - tb) / 1e9 - start_s, a, d) for tm, a, d in frames if a not in EPS_TX and (tm - tb) / 1e9 >= start_s
                  and (secs is None or (tm - tb) / 1e9 < start_s + secs)]
        self.i = 0; self.injected = collections.Counter(); self.dropped = collections.Counter()
        # TVA_V3 openpilot model (12-04): DRIVE only once the EPS's own 0x6A2 (byte 6 bit 2) reports REF_LATCHED, as
        # openpilot gates on it; until then DRIVE frames go out as STANDBY. (A recorded latActive replay otherwise sends
        # DRIVE before the cave aligns -> FAULT INVALID latched for the whole window, A/B a20.)
        self.wait = os.environ.get("TVA_V3") == "1" and os.environ.get("TVA_V3_WAIT", "1") == "1"
        self.latched = False; self.txp = 0; self.drive_held = 0
    def _latch(self):
        log = self.p.fcn0.tx_log
        while self.txp < len(log):
            _, cid, ext, d, _m = log[self.txp]; self.txp += 1
            if cid == 0x6A2 and not ext and len(d) > 6: self.latched = bool(d[6] & 4)
        return self.latched
    def cyc(self, k): return (self.q[k][0] + self.T0) * t.CPU_HZ
    def next_event(self): return self.cyc(self.i) if self.i < len(self.q) else None
    def update(self, now):
        f = self.p.fcn0
        while self.i < len(self.q) and self.cyc(self.i) <= now:
            _, a, d = self.q[self.i]; self.i += 1
            if self.wait and a == 0xE4 and len(d) >= 5 and d[2] == 0x4C and not self._latch():
                n = bytearray(d[:5]); n[0] = n[1] = 0; n[2] = 0x0D
                cs = 0xE + 0x4 + sum((b >> 4) + (b & 0xF) for b in n[:4]) + (n[4] >> 4)
                n[4] = (n[4] & 0xF0) | ((8 - cs) & 0xF); d = bytes(n); self.drive_held += 1
            if f.inject(a, d) is None: self.dropped[a] += 1
            else: self.injected[a] += 1


CLEAR_T, TRAFFIC_T0 = 0.6, 1.0


def v3_frames(R, start_s):
    """TVA_V3=1 (12-04, angle-firmware runs): rewrite every 0xE4 frame as openpilot's protocol v3 would send it from the
    route's own carControl: DRIVE byte 2 = 0x4C with bytes 0-1 = round(-10 * actuators.steeringAngleDeg) (wire sign) while
    latActive, else STANDBY 0x0D with target 0; byte 3 = 0; byte 4 keeps its counter bits, frame checksum recomputed.
    The first TVA_V3_STANDBY seconds of the window (default 4.0) are STANDBY so the EPS can latch angle mode while idle and align
    (emulator: neutral state gp-0x67FE == 2 at ~3.1 s after cold boot; DRIVE before ALIGNED latches FAULT until request drops)."""
    import bisect, math
    frames = R["frames"]; tb = frames[0][0]
    cc = [((e[0] - tb) / 1e9, e[2], e[3]) for e in (R.get("events") or []) if e[1] == "cc"]
    ct = [c[0] for c in cc]; sb = float(os.environ.get("TVA_V3_STANDBY", "4.0"))
    def cks(n, addr=0xE4):
        cs = sum((addr >> (4 * k)) & 0xF for k in range(3))
        for i, b in enumerate(n): cs += (b >> 4) + ((b & 0xF) if i != len(n) - 1 else 0)
        n[-1] = (n[-1] & 0xF0) | ((8 - cs) & 0xF); return bytes(n)
    out = []
    for tm, a, d in frames:
        if a == 0xE4 and len(d) >= 5:
            ts = (tm - tb) / 1e9; i = bisect.bisect_right(ct, ts) - 1
            act, deg = (cc[i][1], cc[i][2]) if i >= 0 else (False, 0.0)
            n = bytearray(d[:5])
            if act and ts - start_s >= sb:
                raw = int(math.floor(-10.0 * deg + 0.5)); raw = max(-32768, min(32767, raw)); n[0:2] = (raw & 0xFFFF).to_bytes(2, "big"); n[2] = 0x4C
            else:
                n[0] = n[1] = 0; n[2] = 0x0D
            n[3] = 0; n[4] &= 0x30; d = cks(n)
        out.append((tm, a, d))
    return out


def start(route, secs, start_s=0.0, clear=True):
    """make an emulator, optionally clear DTCs over UDS at CLEAR_T (no traffic yet), then replay the route from
    TRAFFIC_T0 emulated seconds. Returns (c, p, rp, R, t0)."""
    import uds
    R = load(route); c, p, ram = t.make(); t0 = TRAFFIC_T0 if clear else 0.0
    if os.environ.get("TVA_V3") == "1": R = dict(R, frames=v3_frames(R, start_s))
    rp = Replay(p, R["frames"], start_s, secs, t0); p.timers.append(rp)
    if clear:
        while c.s.cycles < CLEAR_T * t.CPU_HZ: t.run(c, 2e6, p)
        p.uds_clear = (uds.send(c, p, [0x10, 0x03]), uds.send(c, p, [0x14, 0xFF, 0xFF, 0xFF], 0.2))
    return c, p, rp, R, t0


def car_tx(frames, start_s, secs):
    tb = frames[0][0]; out = collections.defaultdict(list)
    for tm, a, d in frames:
        s = (tm - tb) / 1e9 - start_s
        if a in EPS_TX and 0 <= s < secs: out[a].append((s, d))
    return out


def main():
    route = sys.argv[1]; secs = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0; start_s = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    c, p, rp, R, t0 = start(route, secs, start_s, clear=os.environ.get("TVA_CLEAR", "1") == "1")
    print("route", os.path.basename(route), R["meta"], "uds clear", [[x.hex() for x in r] for r in getattr(p, "uds_clear", ())])
    lim = int((secs + t0) * t.CPU_HZ)
    while c.s.cycles < lim:
        st, _ = t.run(c, 2e6, p)
        if st not in (2, 12): print("STOP", c.status_str(), "pc %08x" % c.s.pc); break
    print("emulated %.2f s, state gp-0x67FA=%d, irq %s" % (c.s.cycles / t.CPU_HZ, c.read(t.GP - 0x67FA, 1), dict(p.intc.count)))
    print("injected %d frames over %d ids; dropped (no matching RX buffer): %s" % (sum(rp.injected.values()), len(rp.injected),
          {hex(a): n for a, n in sorted(rp.dropped.items())}))
    em = collections.defaultdict(list)
    for e in p.fcn0.tx_log: em[e[1]].append((e[0] / t.CPU_HZ - t0, e[3]))
    ct = car_tx(R["frames"], start_s, secs)
    for a in sorted(set(em) | set(ct)):
        E, C = em.get(a, []), ct.get(a, [])
        print("0x%03x  emu n=%-4d last %-18s | car n=%-4d last %s" % (a, len(E), E[-1][1].hex() if E else "-", len(C), C[-1][1].hex() if C else "-"))
    return c, p, rp, R


if __name__ == "__main__":
    main()
