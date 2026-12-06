"""Kinematic plant for the TVA emulator: drives the sensor models from what the car's own EPS measured on the route,
then compares what the emulated EPS sends with what the car's EPS sent.
  python3 tva/plant.py ROUTE_rlog.bz2 [secs] [start_s] [out.csv]
Inputs (open loop, 1 kHz, linear interpolation between the car's 100 Hz frames):
  motor angle  <- car 0x14A STEER_ANGLE (bytes 0-1, s16, 0.1 deg): theta_motor = (angle - angle(t0)) / K_STEER
                  (K_STEER = 4096/360/CNT01 = 0.4063 units per motor degree, CNT01 = 28 gp-0x6CC4 counts per 0.1 deg:
                  FACT 12-04 from the emulated firmware, a22 kinematic: gp-0x6CC4 moved 25166 counts = 11.38/motor deg
                  while its 0x14A moved 892; with 0.3556 (= /32, the old sweep) the emulated 0x14A ran 1.144x the car's
                  on the stock and an angle firmware and the motor speed 1.15x. About 24.6:1 motor to handwheel)
  driver torque <- car 0x18F STEER_TORQUE_SENSOR (bytes 0-1, s16) -> RotorSensors.set_torque (the RPS1/2 digital
                  sensors are the torque sensor, see tvaboot.RotorSensors)
Compared: 0x18F bytes 2-3 (DBC "STEER_TORQUE_MOTOR", but FACT: it is MOTOR SPEED in rpm, gp-0x4F50 from FUN_68F52;
k = 0.78-0.81 rpm per 0.1 deg/s steering rate on every recorded route) emulated vs car. No rotor dynamics, no phase currents (the current loop sees zero current;
OPEN whether its monitors tolerate that under load)."""
import os, sys, bisect, collections, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import tvaboot as t, replay

CNT01 = float(os.environ.get("TVA_CNT01", "28"))         # gp-0x6CC4 counts per 0.1 deg of 0x14A
K_STEER = 4096.0 / 360.0 / CNT01
s16 = lambda v: v - 65536 if v & 0x8000 else v


def series(frames, addr, lo, start_s):
    tb = frames[0][0]; ts, vs = [], []
    for tm, a, d in frames:
        if a == addr and len(d) >= lo + 2:
            ts.append((tm - tb) / 1e9 - start_s); vs.append(s16(int.from_bytes(d[lo:lo + 2], "big")))
    return ts, vs


def interp(ts, vs, x):
    if not ts: return 0.0
    i = bisect.bisect_right(ts, x)
    if i <= 0: return vs[0]
    if i >= len(ts): return vs[-1]
    a, b = ts[i - 1], ts[i]
    return vs[i - 1] + (vs[i] - vs[i - 1]) * (x - a) / (b - a) if b > a else vs[i]


class KinematicPlant(t.Periodic):
    PERIOD_S = 0.001
    def __init__(self, p, frames, start_s, t0):
        super().__init__(p); self.t0 = t0
        self.ang = series(frames, 0x14A, 0, start_s); self.tq = series(frames, 0x18F, 0, start_s)
        # the car's 0x14A is 0.1 deg steps at 100 Hz (2.8 motor deg per step); differentiating it for the rotor speed
        # made highway (tiny-motion) windows spiky. Smooth with a centred 50 ms moving average (TVA_ANGSMOOTH frames).
        k = int(os.environ.get("TVA_ANGSMOOTH", "5"))
        if k > 1 and len(self.ang[1]) > k:
            v = self.ang[1]; h = k // 2
            self.ang = (self.ang[0], [sum(v[max(0, i - h):i + h + 1]) / len(v[max(0, i - h):i + h + 1]) for i in range(len(v))])
        self.a0 = interp(*self.ang, 0.0); self.log = []
        # absolute angle at power-on (TVA_TURNS, default on): a real EPS rebuilds it from the ASIC motor-turn counters
        # (kept while off) + the half-turn AMR angle + the EEPROM neutral. Measured on the emulator: motor angle 0 ->
        # gp-0x4EC6 = 2046; position P (gp-0x4EC6 units, 2048 per 180 motor deg = 11.378 per motor deg) and the
        # firmware's gp-0x6CC4 = P - 10 = CNT01 (28) per 0.1 deg of 0x14A (FACT 12-04; was 32). Choose the half-turn index
        # h0 and pre-shift the motor by the residual so gp-0x6CC4 starts at the car's 0x14A angle; the counters then
        # follow the motor (A = 2*floor((P+512)/2048)+1, B = 2*floor((P-512)/2048)+1, valid in their quadrants).
        self.boot_off = 0.0
        if os.environ.get("TVA_TURNS", "1") == "1":
            target = self.a0 * CNT01 + 10 - 2046                       # P - 2046 at motor angle 0 must equal this
            h0 = int(round(target / 2048.0)); r = target - 2048 * h0
            self.boot_off = r / 11.378 * K_STEER                      # 0.1 deg steering units
            self.P0 = 2046 + 2048 * h0
            def turn_counts():
                P = self.P0 + p.motor_abs * 11.378
                return int(2 * math.floor((P + 512) / 2048.0) + 1), int(2 * math.floor((P - 512) / 2048.0) + 1)
            p.turn_counts = turn_counts
            p.set_motor(self.boot_off / K_STEER)
    def period(self): return self.PERIOD_S * t.CPU_HZ
    def route_t(self): return self.p.c.s.cycles / t.CPU_HZ - self.t0
    def fire(self):
        rt = self.route_t()
        # optional warm-up sweep (TVA_SWEEP=seconds): +-SWEEP_DEG steering around the car's angle at the start, so the
        # firmware sees the index sensor edges and learns the steering centre (a car keeps it across ignition cycles)
        sw = float(os.environ.get("TVA_SWEEP", "0")); off = 0.0; doff = 0.0
        if sw > 0 and 0.3 < rt < 0.3 + sw:
            A = float(os.environ.get("TVA_SWEEP_DEG", "20")); w = 2 * math.pi / 2.0
            off = A * math.sin(w * (rt - 0.3)) * 10; doff = A * w * math.cos(w * (rt - 0.3)) * 10   # 0.1 deg units
        self.p.steer_abs = (interp(*self.ang, rt) + off) * 0.1
        # absolute-angle alignment (TVA_ALIGN, default on): the firmware's absolute angle comes from the motor angle at
        # power-on + the EEPROM neutral, so the plant's arbitrary motor zero leaves a constant offset vs the car's 0x14A
        # (0.8 deg on one recorded drive). At 1.0 s measure emulated - car 0x14A and ramp it out over 0.2 s (before LKAS can
        # engage at ~5 s). An angle-loop firmware would otherwise push against the offset all drive.
        # (12-04: default OFF since TVA_TURNS rebuilds the absolute angle at power-on; measuring at 1.0 s mistook the
        # firmware's processing lag during fast steering (~6 deg) for an offset on one recorded drive)
        if os.environ.get("TVA_ALIGN", "0") == "1":
            if not hasattr(self, "align"):
                self.align = None; self.align_t = None
            if self.align is None and rt >= 1.0:
                tx = [x[3] for x in self.p.fcn0.tx_log if x[1] == 0x14A]
                if tx:
                    emu = s16(int.from_bytes(tx[-1][0:2], "big"))
                    if emu != 0x7FFF: self.align = emu - interp(*self.ang, rt); self.align_t = rt
            if self.align is not None:                              # ramp at <= 20 deg/s steering (0.2 s minimum)
                dur = max(0.2, abs(self.align) * 0.1 / 20.0)
                off -= self.align * min(1.0, (rt - self.align_t) / dur)
        th = (interp(*self.ang, rt) + off + self.boot_off - self.a0) / K_STEER
        if getattr(self.p, "motor", None) is not None:          # electrical model: smooth rotor (angle + speed)
            vel = ((interp(*self.ang, rt + 0.005) - interp(*self.ang, rt - 0.005)) / 0.01 + doff) / K_STEER
            self.p.motor.target(th, vel)
        else:
            self.p.set_motor(th)
        self.p.rps.set_torque(interp(*self.tq, rt))
        m = getattr(self.p, "motor", None)
        if m is not None:                                         # 1 ms log for the mechanical-plant fit (rplant.py)
            self.log.append((rt, m.torque, m.iq, m.id, self.p.c.read(t.GP - 0x67FA, 1)))


class ClosedPlant(KinematicPlant):
    """closed loop (TVA_CLOSED=1, needs TVA_MOTOR=1): until TVA_CL_T0 (default 6 s, after LKAS is active) the rotor
    follows the car (kinematic, as KinematicPlant); then it follows a physical 2nd-order steering model on the
    handwheel-angle scale (deg), driven by the emulated motor torque:
        th'' = G*( sgn*Tm(t-d) - (k0 + k2*v^2 + k3*|th|)*th + b + kt*T ) - C*th'   (sgn +1 = physical, 12-04)
    Sign FACT-derived from open-loop data: +Tm steers toward negative angle (static Tm ~ -k(v)*angle).
    k0/k2/b/kt = static load curve fitted from open-loop windows (rplant_fit5.json is the shipped fit); G (gain per unit
    inertia) and C (damping) are identified closed loop by scoring the angle against the car. Params come from
    TVA_PLANT_JSON (default tva/rplant_fit5.json) with env overrides TVA_PL_<NAME>. The torque sensor keeps reading
    the car's recorded driver torque (hands-off windows). clog = (t, sim angle, car angle, sim rate)."""
    def __init__(self, p, frames, start_s, t0, fit):
        super().__init__(p, frames, start_s, t0); self.par = dict(fit)
        for key in ("G", "C", "d", "k0", "k2", "k3", "b", "kt", "sgn", "Fs", "Fc"):
            if os.environ.get("TVA_PL_" + key): self.par[key] = float(os.environ["TVA_PL_" + key])
        F = frames; tb = F[0][0]
        self.spd = ([(tm - tb) / 1e9 - start_s for tm, a, d in F if a == 0x158], [int.from_bytes(d[0:2], "big") * 0.01 / 3.6 for tm, a, d in F if a == 0x158])
        self.t_cl = float(os.environ.get("TVA_CL_T0", "6.0")); self.hist = []; self.clog = []; self.th = None; self.w = 0.0
    def fire(self):
        rt = self.route_t()
        if rt < self.t_cl:
            KinematicPlant.fire(self); return
        k = self.par; m = self.p.motor
        if self.th is None:                                   # hand over from the car's state
            self.th = interp(*self.ang, rt) * 0.1; self.w = (interp(*self.ang, rt + 0.02) - interp(*self.ang, rt - 0.02)) / 0.04 * 0.1
        self.hist.append(m.torque); ds = int(round(k["d"] / self.PERIOD_S))
        tm = self.hist[-1 - ds] if len(self.hist) > ds else self.hist[0]
        T = interp(*self.tq, rt); v = interp(*self.spd, rt)
        sg = k.get("sgn", -1.0)                                   # torque direction: +1 => +Tm accelerates +angle
        drive = k["G"] * (sg * tm - (k["k0"] + k["k2"] * v * v + k.get("k3", 0.0) * abs(self.th)) * self.th + k["b"] + k["kt"] * T)
        # stick-slip (12-06, TVA_PL_Fs / TVA_PL_Fc, motor-Nm equivalent; 0 = the viscous-only plant, bit-identical): stuck while
        # |drive| <= G*Fs, kinetic friction G*Fc against the motion, sticks again when the rate crosses zero
        Fs, Fc = k.get("Fs", 0.0) * k["G"], k.get("Fc", 0.0) * k["G"]
        if Fs <= 0 and Fc <= 0:
            acc = drive - k["C"] * self.w
            self.w += self.PERIOD_S * acc; self.th += self.PERIOD_S * self.w
        elif self.w == 0.0 and abs(drive) <= Fs:
            pass                                                  # stuck: static friction holds the rack
        else:
            dirn = math.copysign(1.0, self.w if self.w != 0.0 else drive)
            w0 = self.w; self.w += self.PERIOD_S * (drive - k["C"] * self.w - Fc * dirn)
            if w0 != 0.0 and self.w * w0 <= 0: self.w = 0.0      # rate crossed zero: stick
            self.th += self.PERIOD_S * self.w
        m.target((self.th * 10 + self.boot_off - self.a0) / K_STEER, self.w * 10 / K_STEER)
        self.p.steer_abs = self.th; self.p.rps.set_torque(T)
        self.log.append((rt, m.torque, m.iq, m.id, self.p.c.read(t.GP - 0x67FA, 1)))
        self.clog.append((rt, self.th, interp(*self.ang, rt) * 0.1, self.w))

def corr(x, y):
    n = len(x)
    if n < 3: return float("nan")
    mx, my = sum(x) / n, sum(y) / n
    sxy = sum((a - mx) * (b - my) for a, b in zip(x, y)); sxx = sum((a - mx) ** 2 for a in x); syy = sum((b - my) ** 2 for b in y)
    return sxy / (sxx * syy) ** 0.5 if sxx > 0 and syy > 0 else float("nan")


def main():
    route = sys.argv[1]; secs = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
    start_s = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0; out = sys.argv[4] if len(sys.argv) > 4 else None
    c, p, rp, R, t0 = replay.start(route, secs, start_s, clear=False)
    if os.environ.get("TVA_CLOSED") == "1":
        import json
        kp = ClosedPlant(p, R["frames"], start_s, t0, json.load(open(os.environ.get("TVA_PLANT_JSON", os.path.join(HERE, "rplant_fit5.json")))))
    else:
        kp = KinematicPlant(p, R["frames"], start_s, t0)
    kp.start(0); p.timers.append(kp)
    G = t.GP; states = []
    lim = int((secs + t0) * t.CPU_HZ)
    while c.s.cycles < lim:
        st, _ = t.run(c, 2e6, p)
        if st not in (2, 12): print("STOP", c.status_str(), "pc %08x" % c.s.pc); break
        s = c.read(G - 0x67FA, 1)
        if not states or states[-1][1] != s: states.append((round(c.s.cycles / t.CPU_HZ - t0, 3), s))
    print("route", os.path.basename(route), R["meta"]["fp"], "states", states)
    em = [(e[0] / t.CPU_HZ - t0, e[3]) for e in p.fcn0.tx_log if e[1] == 0x18F]
    ca = replay.car_tx(R["frames"], start_s, secs)[0x18F]
    cts = [x[0] for x in ca]
    rows = []
    for te, d in em:
        if te < 0.3: continue                                        # before state 4
        i = bisect.bisect_left(cts, te)
        if i >= len(ca): break
        cd = ca[i][1]
        rows.append((te, s16(int.from_bytes(d[0:2], "big")), s16(int.from_bytes(cd[0:2], "big")),
                     s16(int.from_bytes(d[2:4], "big")), s16(int.from_bytes(cd[2:4], "big"))))
    if out and kp.log:
        import pickle
        pickle.dump({"log": kp.log, "route": route, "start_s": start_s, "secs": secs, "closed": getattr(kp, "clog", None),
                     "tx": [(e[0] / t.CPU_HZ - t0, e[1], bytes(e[3])) for e in p.fcn0.tx_log if e[1] in (0x14A, 0x18F)]}, open(out + ".motor.pkl", "wb"))
    if getattr(kp, "clog", None):
        import numpy as np
        C = np.array(kp.clog); m = C[:, 0] > kp.t_cl + 0.5
        e = C[m, 1] - C[m, 2]
        print("CLOSED LOOP angle: rms err %.2f deg, max %.2f deg, car angle sd %.2f deg, corr %.3f" % (
            np.sqrt(np.mean(e ** 2)), np.abs(e).max(), np.std(C[m, 2]), np.corrcoef(C[m, 1], C[m, 2])[0, 1]))
    if out:
        with open(out, "w") as f:
            f.write("t,emu_tq_sensor,car_tq_sensor,emu_tq_motor,car_tq_motor\n")
            for r in rows: f.write("%.3f,%d,%d,%d,%d\n" % r)
    if rows:
        em_s, ca_s, em_m, ca_m = ([r[k] for r in rows] for k in (1, 2, 3, 4))
        print("0x18F torque sensor: corr %.3f  emu mean %.1f car mean %.1f" % (corr(em_s, ca_s), sum(em_s) / len(em_s), sum(ca_s) / len(ca_s)))
        print("0x18F motor speed  : corr %.3f  emu mean %.1f car mean %.1f  emu |max| %d car |max| %d  n %d" %
              (corr(em_m, ca_m), sum(em_m) / len(em_m), sum(ca_m) / len(ca_m), max(map(abs, em_m)), max(map(abs, ca_m)), len(rows)))
    return c, p, rows


if __name__ == "__main__":
    main()
