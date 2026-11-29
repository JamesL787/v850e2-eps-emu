"""M4 sensor replay: CAN replay + torque sensor (ADC ch14/12) from the logged 0x18F torque + motor angle sensor
(ADC ch5/ch3 sin/cos) from the logged steering angle 0x156 with electrical angle = theta0 + K * steer_deg.
  [M4_START=s] python3 run_m4.py SEG.pkl SECONDS K [out.pkl]
Outputs per 10 ms: emulated 0x18F (torque, rate) and 0x1AB (current magnitude) vs the car's frames.
"""
import _env, paths  # noqa: F401  (sys.path + data/out locations)
import sys, os, math, pickle, bisect
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from probe import Replay
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "v850emu")); import boot

def angle_sensor(r, which):
    """motor angle sensor sin/cos (ADC ch3 = sin, ch5 = cos assumed) for THIS image's car: centre (gp-0x7C7C/7C78) and
    live values from its RAM dump -> (centre, amplitude, angle). Pilot: centre 32656/32739, live 38016/52064."""
    import struct
    snap = open(boot.car(which)[0], "rb").read()
    cen = {3: struct.unpack_from("<H", snap, boot.gv(which, 0x7C7C) - boot.SNAP_BASE)[0],
           5: struct.unpack_from("<H", snap, boot.gv(which, 0x7C78) - boot.SNAP_BASE)[0]}
    l3, l5 = r.p.adc_normal[3], r.p.adc_normal[5]
    return cen, math.hypot(l3 - cen[3], l5 - cen[5]), math.atan2(l3 - cen[3], l5 - cen[5])


def steer_series(fr):
    # 0x156 STEERING_SENSORS bytes0-1 signed angle, 0.1 deg. Log timestamps jitter (several
    # frames share one event time) -> re-time on the nominal 10 ms grid anchored at the first frame.
    s = [(t, int.from_bytes(d[0:2], "big", signed=True) * 0.1) for t, b, a, d in fr if b == 0 and a == 0x156]
    t0, t1 = s[0][0], s[-1][0]; dt = (t1 - t0) / (len(s) - 1)
    return [(t0 + k * dt, a) for k, (_, a) in enumerate(s)]


def setup(pkl, K, start=0.0, which="pilot"):
    """replay with torque + motor-angle drivers; returns (Replay, on_ms)"""
    r = Replay(pkl, which=which, start=start); tq_ms = r.torque_input()
    e4s = float(os.environ.get("M4_E4SCALE", "1"))        # diagnostic: scale the injected 0xE4 torque request
    if e4s != 1:
        def sc(d):
            v = int.from_bytes(d[0:2], "big", signed=True); v = max(-32768, min(32767, int(round(v * e4s))))
            n = bytearray(v.to_bytes(2, "big", signed=True) + bytes(d[2:]))
            cs = 0xE + 0x4                                      # Honda checksum (verified on the logged 0xE4 frames)
            for i, b in enumerate(n): cs += (b >> 4) + ((b & 0xF) if i != len(n) - 1 else 0)
            n[-1] = (n[-1] & 0xF0) | ((8 - cs) & 0xF); return bytes(n)
        r.ins = [(t, a, sc(d) if a == 0xE4 else d) for t, a, d in r.ins]
    cen, amp, th0 = angle_sensor(r, which)
    st = steer_series(r.fr); sts = [x[0] for x in st]; a0 = None
    def on_ms(rr):
        nonlocal a0
        tq_ms(rr)
        tl = rr.tlog(); i = max(0, min(len(st) - 2, bisect.bisect_right(sts, tl) - 1))
        (ta, aa), (tb, ab) = st[i], st[i + 1]
        ang = aa + (ab - aa) * min(1.0, max(0.0, (tl - ta) / (tb - ta))) if tb > ta else aa   # linear interpolation
        if a0 is None: a0 = ang
        th = th0 + K * math.radians(ang - a0)
        rr.p.adc_dyn[3] = int(cen[3] + amp * math.sin(th)) & 0xFFF0
        rr.p.adc_dyn[5] = int(cen[5] + amp * math.cos(th)) & 0xFFF0
    return r, on_ms


def main():
    pkl, secs, K = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    r, on_ms = setup(pkl, K, float(os.environ.get("M4_START", "0")), os.environ.get("M4_IMAGE", "pilot"))
    tx0 = len(r.p.fcn0.tx_log)
    import collections
    img = os.environ.get("M4_IMAGE", "pilot"); gv = lambda o: boot.gv(img, o)
    faults = collections.OrderedDict(); r.hooks[boot.FAULT_FN[img]] = lambda c: faults.setdefault(c.s.r[6] & 0xFF, (round(r.tlog() - r.t0, 3), hex(c.s.r[31])))
    r.c.set_stops(list(r.hooks))
    r.advance(secs, on_ms)
    print("end state %x run %d mode %d faults-reported %s" % (r.c.read(gv(0x6138), 1), r.c.read(gv(0x4CF4), 1), r.c.read(gv(0x4CE8), 1), dict(faults)))
    emu = [(r.t0 + (cy - r.c0) / 80e6, cid, d) for cy, cid, ext, d, m in r.p.fcn0.tx_log[tx0:]]
    car = [(t, a, d) for t, b, a, d in r.fr if b == 0 and a in (0x18F, 0x1AB) and r.t0 <= t <= r.t0 + secs]
    out = {"emu": emu, "car": car, "K": K, "t0": r.t0}
    pickle.dump(out, open(sys.argv[4] if len(sys.argv) > 4 else paths.out("m4_out.pkl"), "wb"))
    def f18(d): return int.from_bytes(d[0:2], "big", signed=True), int.from_bytes(d[2:4], "big", signed=True)
    def f1ab(d): return ((d[0] & 3) << 8) | d[1], d[0] >> 2
    for name, cid, fn in (("18F", 0x18F, f18), ("1AB", 0x1AB, f1ab)):
        e = [(t, fn(d)) for t, c, d in emu if c == cid]; k = [(t, fn(d)) for t, c, d in car if c == cid]
        print(name, "emu n %d car n %d" % (len(e), len(k)))
        for j in range(0, min(len(e), len(k)), max(1, len(e) // 12)):
            print("   t+%.2f emu %s car %s" % (e[j][0] - r.t0, e[j][1], k[j][1]))


if __name__ == "__main__":
    main()
