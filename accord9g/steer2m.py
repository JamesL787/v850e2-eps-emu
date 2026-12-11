"""2-mass steering plant for the T2F bench (port of the Clarity plant2: the Clarity SH-2A model's plant2, copied here as
clarity_plant2.py). Motor/rack side (theta_m, steering-wheel degrees) + steering wheel (theta_w) on a torsion bar:
  motor torque  u = Ku * (Vq - ke * wm)         (Vq = q-axis duty from power_stage.Motor, wm in deg/s: back-EMF)
  rotor angle   theta_e = th_e0 + E * radians(theta_m)          -> MotorSensor.theta (commutation follows the rack)
  torque sensor twist_raw = Gts * K*(theta_w - theta_m)/g        (wheel ahead of motor = positive, physical sign)
Units follow plant2 (torques in its 'command counts'); Ku, ke, E, Gts are T2F unknowns (placeholders until route logs fit them).
Speed v (m/s) from the CAN feed. Driver torque on the rim: th_driver (plant2 sensor counts)."""
import math, irq, clarity_plant2 as P2
# Route fit (T2F_ROUTE_20261201/analysis/fit_plant.py) was made hands-off with the wheel riding on the motor; the bench uses
# the same wheel-side constants so the fitted motor-side numbers keep their meaning.
WHEEL_FIT = dict(Fw=0.0, imb=0.0, Jw=0.002, K=200.0, cw=0.02)
class Steer2M:
    def __init__(self, c, kph=60.0, Ku=6000.0, ke=0.0006, E=60.0, th_e0=0.7, Gts=4.0, params=None, KI=None):
        self.c = c; self.v = kph / 3.6; self.Ku, self.ke, self.E, self.th_e0, self.Gts, self.KI = Ku, ke, E, th_e0, Gts, KI
        self.p = dict(P2.DEFAULT); self.p.update(params or {})
        self.pl = P2.Plant2(self.p, 0.0, 0.0, self.v, offset=0.0); self.driver = 0.0; self.last = None; self.u = 0.0
        c._steer = self
        if getattr(c, '_msensor', None): c._msensor.theta = th_e0
    def step(self):
        c = self.c; now = c.s.cycles
        if self.last is None: self.last = now; return
        dt = (now - self.last) / irq.CPU_HZ
        if dt < 50e-6: return
        self.last = now
        if self.KI is not None and getattr(c, '_motor', None):
            self.u = self.KI * c._motor.iq()      # 12-01: torque from the model q current (back-EMF/lag already in Motor.currents)
        else:
            vq = c._motor.vq() if getattr(c, '_motor', None) else 0.0
            self.u = self.Ku * vq - abs(self.Ku) * self.ke * self.pl.wm      # back-EMF opposes motion whatever the wiring sign
        self.pl.step(min(dt, 1e-3), -self.u, self.v, self.driver)          # plant2.step takes u_raw = -U
        if getattr(c, '_msensor', None): c._msensor.theta = self.th_e0 + self.E * math.radians(self.pl.thm)
    def twist_raw(self):
        return self.Gts * self.pl.K_twist() if hasattr(self.pl, 'K_twist') else self.Gts * self.p['K'] * (self.pl.thw - self.pl.thm) / self.p['g']
