"""STAND-IN power stage for the T2F board, inferred from what the firmware expects (not from a schematic):
- Kick output P3.5 (0x3FFF406 b5) is toggled once per tick by FUN_1F930 once 0x57A1 is set. An external circuit returns one pulse
  per rising edge on an interrupt pin: vector n=10 (IC 0x3FFF124) -> stub 0x263A4 -> table 0x7B10 -> FUN_12D7C counts gp+0x4D62;
  FUN_12E2C wants 4..6 pulses per 10-tick window (DAT_2A39=3 < n < DAT_2A38=7) twice -> 0x57A2 = 1.
- Inputs P6 (0x3FFF40C): b7 = power/IG OK (1 -> 0x5ACB), b5 = SCS (1 = not grounded), b4 / b6 = stage feedback (0 -> 0x5680 /
  0x57A3). Before the stage is up the firmware needs b4 = b6 = 0 (to set 0x57A1); sequencer step 0 then needs both 1. Modelled as:
  feedback b4/b6 = 1 while kick pulses are arriving (last rising edge within 20 ticks; the kick runs from a slower scheduler slot, ~8 ticks per edge and >= 6 edges so far)."""
import irq, os as _osp
# 12-08 opt-in: P64B="start,end,low,period" (scenario ms, the harness sets c._ms) forces P6.4 low for `low` ms of every `period` ms
# inside [start, end) -- e.g. motor-off bursts seen in a recorded drive. ECHODROP=1 also withholds the kick-echo pulse (IC n=10) while low.
_P64B = [int(x) for x in _osp.environ['P64B'].split(',')] if _osp.environ.get('P64B') else None
_ECHODROP = _osp.environ.get('ECHODROP') == '1'
def p64_low(c):
    if not _P64B: return False
    ms = getattr(c, '_ms', -1); a, b, lo, per = _P64B
    return a <= ms < b and (ms - a) % per < lo
P3, P6 = 0x3FFF406, 0x3FFF40C
TICK = 15750                     # tick period in CPU cycles (0.25 ms at 63 MHz)
class PowerStage:
    def __init__(self, c, ig=1, scs_grounded=0):
        self.c = c; self.ig = ig; self.scs = scs_grounded; self.edges = 0; self.last = None; self.prev = 0
        c._pstage = self
    def on_write(self, a, n, v):
        if a == P3:
            b = (v >> 5) & 1
            if b and not self.prev:
                self.edges += 1; self.last = self.c.s.cycles
                self.c._kick = getattr(self.c, '_kick', 0) + 1
                if not (_ECHODROP and p64_low(self.c)):
                    regs = self.c._regs; regs[irq.IC(10)] = regs.get(irq.IC(10), 0x47) | 0x80
            self.prev = b
    def up(self):
        return self.last is not None and self.edges >= 6 and self.c.s.cycles - self.last < 20 * TICK
    def read_p6(self, base):
        """P6.4 / P6.6 = motor-terminal monitors: high when the stage is up, pulled low when that terminal's low side is on
        (P3 b0 = stage enable FUN_20168/20160, P3 b3 / b4 = low-side gates FUN_200DC; sequencer step 4 FUN_BE94 turns on
        enable + both low sides and expects P6.4 low, else fault 0x19)"""
        u = 1 if self.up() else 0
        p3 = self.c._regs.get(P3, 0); en = p3 & 1
        a = u and not (en and p3 & 0x08); b = u and not (en and p3 & 0x10)
        # 12-02: P3 b3 / b4 are torque-DIRECTION outputs (FUN_1FC8C(1, 0x5644) every current-loop cycle: b3 if 0x5644 < 0 else b4),
        # FUN_1FBFC sets both for the step-4 interlock test. The 11-30 stand-in (each output pulls its monitor low) made every
        # negative-torque-sensor cycle read as a stage fault (0x5680 -> 0x578C current cut) = bench-only sign asymmetry.
        # P6AND=1: monitors drop only with enable + BOTH direction outputs on (the step-4 pattern).
        if __import__('os').environ.get('P6AND') == '1':
            both = en and (p3 & 0x18) == 0x18; a = u and not both; b = u and not both
        if p64_low(self.c): a = 0
        return (base & 0x0F) | (int(a) << 4) | ((0 if self.scs else 1) << 5) | (int(b) << 6) | (self.ig << 7)

class EnginePulse:
    """STAND-IN engine-speed pulse input (FUN_1E1D8 capture / FUN_1E188 overflow -> gp+0x5672 = K/avg period, K = 118125000;
    'engine running' (0x5779 via FUN_D118) needs 0x5672 >= 500). Timer 0x680 (CTL0 0x84: run, timer clock 63 MHz/16 = 3.9375 MHz,
    irq.TPC timer counts per CPU cycle) is free-running 16-bit: overflow -> IC n=51 (0x3FFF176); a pulse latches the count into 0x3FFF68A and
    raises n=49 (0x3FFF172). value = K / counts, i.e. counts = K / value."""
    K = 118125000; DIV = 16
    def __init__(self, c, value=1600):
        self.c = c; self.set(value); self.next_pulse = None; self.next_ovf = None; c._engine = self
    def set(self, value):
        self.period = int(self.K / value * self.DIV / irq.TPC) if value else None        # CPU cycles between pulses
    def poll(self):
        c, regs = self.c, self.c._regs
        armed = (regs.get(0x3FFF680, 0) & 0x80) and not (regs.get(irq.IC(49), 0x47) & 0x40 and regs.get(irq.IC(51), 0x47) & 0x40)
        if not armed: self.next_pulse = self.next_ovf = None; return 1 << 60     # only once the app unmasks n=49/51 (power-up self-test polls 0x176 masked)
        now = c.s.cycles
        ovf = int(65536 * self.DIV / irq.TPC)
        if self.next_ovf is None: self.next_ovf = (now // ovf + 1) * ovf
        if self.next_pulse is None and self.period: self.next_pulse = now + self.period
        if now >= self.next_ovf:
            regs[irq.IC(51)] = regs.get(irq.IC(51), 0x47) | 0x80; self.next_ovf += ovf
        if self.period and now >= self.next_pulse:
            cnt = int(now * irq.TPC // self.DIV) & 0xFFFF; regs[0x3FFF68A] = cnt & 0xFF; regs[0x3FFF68B] = cnt >> 8
            regs[irq.IC(49)] = regs.get(irq.IC(49), 0x47) | 0x80; self.next_pulse += self.period
        return min(self.next_ovf, self.next_pulse or 1 << 60)

class MotorSensor:
    """STAND-IN motor position sensor (sin/cos on ADC0 ch1 = 0x3FFF224 -> gp+0x5640 and ADC1 ch1 = 0x3FFF264 -> gp+0x5642,
    10-bit left-aligned). Excitation = timer 0x600 output: on while timer 0x600 runs (b7) with its output enabled (0x3FFF603 b2;
    FUN_20354 off / FUN_2036C on, timer 0x620 at 0x623 likewise). Excitation off -> both channels at the 0x8000 offset
    (sequencer step 8 FUN_F2A0 calibrates offsets 0x5788/0x578A there, window DAT_1F7C..1F7A). Excitation on -> offset +
    amp*cos/sin(theta); step 11 FUN_AD9C needs ((cos-off)^2+(sin-off)^2)>>17 in (939, 6525) -> amp ~11100..29200 (fault 0x24)."""
    COS, SIN = 0x3FFF224, 0x3FFF264
    def __init__(self, c, theta=0.0, amp=20000):
        self.c = c; self.amp = amp; self.theta = theta; c._msensor = self
    def set(self, theta): self.theta = theta
    def excited(self):
        r = self.c._regs; return bool(r.get(0x3FFF600, 0) & 0x80) and bool(r.get(0x3FFF603, 0) & 4)
    def read(self, a, n):
        import math
        base = self.COS if a in (self.COS, self.COS + 1) else self.SIN
        f = math.cos if base == self.COS else math.sin
        v = 0x8000 + (self.amp * f(self.theta) if self.excited() else 0)
        v = int(v) & 0xFFC0
        if n == 2 and a == base: return v
        return (v >> 8) if a == base + 1 else v & 0xFF

class Motor:
    """STAND-IN motor + sense model (remapped 11-30 after FUN_18330 showed 0x566E/0x5670 are phase currents in a dq transform).
    PWM: timer 0x540 (run b7) compare registers 0x55E/0x55C/0x55A on carrier 0x558 (gp+0x54BE); bridge enable P3 b0.
    Phase duty d_k = (carrier - cmp)/carrier, k = 0,1,2 for 0x55E/0x55C/0x55A.
      phase currents  ADC0 ch0 (0x222 -> 0x563C -> 0x566E) = Iu, ADC1 ch0 (0x262 -> 0x563E -> 0x5670) = Iv; resistive model
                      i_k = (d_k - mean d) [- back-EMF], raw = 0x8000 + Gi*i_k (offsets 0x5AA0/0x5AA2 = 0x8000, gains ~1.076).
                      Sequencer step 15 (fixed pattern 0.5 / ramp / 0.05) needs Iu > +629, Iv < -629; step 18 compares with the sub-CPU.
      phase voltages  ADC0 ch2 (0x226 -> 0x5664), ADC1 ch2 (0x266 -> 0x5666), ADC0 ch3 (0x228 -> 0x5668): raw = Vb0 + Vspan*d_k
                      (open-phase monitor 0x20, FUN_B88C, compares them while the current command is large).
      torque sensor   ADC0 ch7 (0x230 -> 0x5638 -> 0x5644 = ((raw - 0x5AA4)*200 - 0x640000) >> 8): raw = 0x8000 + 0x5AA4 + Gts*twist,
                      twist from the 2-mass plant (steer2m.py) or 0.
    q-axis duty Vq = -(Va*cos th + Vb*sin th) at the MotorSensor angle (convention fitted to the firmware's output)."""
    CUR = {0x3FFF222: 1, 0x3FFF262: 2}; CUR_SIGN = 1.0      # FITTED (cursearch2): ADC0 ch0 = phase 1 (0x55C), ADC1 ch0 = phase 2 (0x55A)
    import os as _os2                                         # 12-01 A/B: CUR_SWAP=1 swaps the two sensed phases, CUR_SIGN env polarity
    # 12-01 REFIT with a moving rotor + route-fitted plant: the 11-30 cursearch2 wiring was fitted together with the wrong -theta
    # angle and made the firmware current loop run away (iq opposite to Vq, overcurrent bursts). Car-consistent set (defaults):
    # sensed phases swapped + inverted, angle +theta, offset 0. CUR_SWAP=0 CUR_SIGN=1 TH_SIGN=-1 restore the 11-30 model.
    if _os2.environ.get('CUR_SWAP', '1') == '1': CUR = {0x3FFF222: 2, 0x3FFF262: 1}
    if _os2.environ.get('CUR_MAP'): _a, _b = (int(x) for x in _os2.environ['CUR_MAP'].split(',')); CUR = {0x3FFF222: _a, 0x3FFF262: _b}   # 12-01 sweep: duty index of each sensed phase
    CUR_SIGN = float(_os2.environ.get('CUR_SIGN', '-1.0'))
    # -> firmware phases U, V, W = duty index 1, 2, 0. Park frame below uses alpha along U.
    # 12-01 CORRECTED with a moving rotor (fitted plant): the firmware dq frame (0x565C = Vd, 0x565E = Vq commands) turns at +theta,
    # offset ~+12 deg (+-18; regression of frame offset vs rotor angle, slope -1.9 with the old -theta). The 11-30 thsearch fit
    # (-theta) was made on a stalled rotor where the sign is not observable. Env TH_SIGN / TH_OFF override for A/B.
    import os as _os
    TH_SIGN = float(_os.environ.get('TH_SIGN', '1.0')); TH_OFF = float(_os.environ.get('TH_OFF', '0.0'))
    # 12-02: model phase naming u, v, w = duty indices PHASES (default '1,2,0' = 11-30 wiring). The firmware's own convention, fitted
    # exactly from its Park / inverse-Park (lab FINDINGS 12-02): U = 0x55E (idx 0), V = 0x55A (idx 2), W = 0x55C (idx 1); ADC0 ch0 = +Iu,
    # ADC1 ch0 = +Iv. Physically consistent set: PHASES=0,2,1 CUR_MAP=0,2 CUR_SIGN=1 TH_SIGN=1 TH_OFF=1.5708.
    PH = tuple(int(x) for x in _os.environ.get('PHASES', '1,2,0').split(','))
    VOLT = {0x3FFF226: 0, 0x3FFF266: 1, 0x3FFF228: 2}
    TQ = 0x3FFF230; TQ2 = 0x3FFF270
    def __init__(self, c, Gi=8000.0, Vb0=16000.0, Vspan=40000.0, G=0.0, driver=0.0):
        self.c = c; self.Gi = Gi; self.Vb0 = Vb0; self.Vspan = Vspan; self.G = G; self.driver = driver; c._motor = self
    def duties(self):
        r = self.c._regs
        if not (r.get(0x3FFF540, 0) & 0x80 and r.get(0x3FFF406, 0) & 1): return None
        w = lambda a: r.get(a, 0) | r.get(a + 1, 0) << 8
        car = w(0x3FFF558) or 1
        return [max(0.0, min(1.0, (car - w(a)) / car)) for a in (0x3FFF55E, 0x3FFF55C, 0x3FFF55A)]
    def ab(self):
        import math
        d = self.duties()
        if d is None: return 0.0, 0.0
        u, v, w = d[self.PH[0]], d[self.PH[1]], d[self.PH[2]]         # model phase naming (PHASES env)
        return (2 * u - v - w) / 3, (v - w) / math.sqrt(3)
    def vq(self):
        import math
        va, vb = self.ab(); th = self.c._msensor.theta if getattr(self.c, '_msensor', None) else 0.0
        t = self.TH_SIGN * th + self.TH_OFF
        return -va * math.sin(t) + vb * math.cos(t)                    # standard Park q
    def emf(self):
        """back-EMF phase voltages (duty units) by duty index: pure q-axis E_q = ke * w (steer2m ke, w = motor-side deg/s),
        alpha/beta = (-E_q sin t, E_q cos t) in the same Park frame as vq(); phases u, v, w = duty index 1, 2, 0."""
        import math
        st = getattr(self.c, '_steer', None)
        if st is None or not st.ke: return [0.0, 0.0, 0.0]
        th = self.c._msensor.theta if getattr(self.c, '_msensor', None) else 0.0
        t = self.TH_SIGN * th + self.TH_OFF; eq = st.ke * st.pl.wm * (1 if (st.KI if st.KI is not None else st.Ku) >= 0 else -1)   # 12-01: sign of the torque law in use (KI when set)
        ea, eb = -eq * math.sin(t), eq * math.cos(t)
        eu, ev, ew = ea, -ea / 2 + math.sqrt(3) / 2 * eb, -ea / 2 - math.sqrt(3) / 2 * eb
        out = [0.0, 0.0, 0.0]; out[self.PH[0]], out[self.PH[1]], out[self.PH[2]] = eu, ev, ew
        return out
    TAU = float(__import__('os').environ.get('TAU', '0.002'))  # s: winding L/R lag (0 = 11-30 purely resistive model)
    OUTEN = __import__('os').environ.get('OUTEN', '0') == '1'
    def bridge_on(self):
        """12-02: timer output enables 0x542/0x543 (FUN_206D0..207F0): six FET outputs, enable bits 542 b2/b4/b6, 543 b0/b2/b4 with
        level bits above each. Normal drive FUN_1F174 sets all six (542 & 0xFC = 0x54, 543 & 0x3F = 0x15); the FET-short test FUN_AFD8
        (fault 0x12, FUN_1F070) leaves four off = no current path, Iu must stay > -9437. OUTEN=1: no phase current unless all six on."""
        if not self.OUTEN: return True
        # power-up tests enable subsets: 0x00/0xD4 (lows only), 0x04/0xD0 step 15 (one high + one low: current), 0xD0/0xC0 FET-short
        # test (highs only). Rule: a current path needs >= 1 high-side (542 b2/b4/b6) AND >= 1 low-side (543 b0/b2/b4) output on.
        r = self.c._regs; return bool(r.get(0x3FFF542, 0) & 0x54) and bool(r.get(0x3FFF543, 0) & 0x15)
    def currents(self):
        d = self.duties()
        if d is not None and not self.bridge_on(): d = None
        if d is None: tgt = [0.0, 0.0, 0.0]
        else:
            m = sum(d) / 3; e = self.emf(); tgt = [x - m - ek for x, ek in zip(d, e)]
        if not self.TAU: return tgt
        import math, irq
        now = self.c.s.cycles; st = getattr(self, '_ist', None)
        if st is None: self._ist = [list(tgt), now]; return tgt
        dt = (now - st[1]) / irq.CPU_HZ
        if dt > 0:
            a = 1.0 - math.exp(-dt / self.TAU); st[0] = [i + (t - i) * a for i, t in zip(st[0], tgt)]; st[1] = now
        return st[0]
    def iq(self):
        """physical q-axis current of the model (raw ADC counts: Gi x duty units, lagged by TAU), same Park frame as vq()"""
        import math
        cur = self.currents(); u, v, w = cur[self.PH[0]], cur[self.PH[1]], cur[self.PH[2]]
        ia, ib = (2 * u - v - w) / 3, (v - w) / math.sqrt(3)
        th = self.c._msensor.theta if getattr(self.c, '_msensor', None) else 0.0
        t = self.TH_SIGN * th + self.TH_OFF
        return self.Gi * (-ia * math.sin(t) + ib * math.cos(t))
    def twist(self):
        st = getattr(self.c, '_steer', None)
        return st.twist_raw() if st is not None else self.G * self.vq() + self.driver
    def _ret(self, v, a, base, n):
        v = int(max(0, min(0xFFC0, v))) & 0xFFC0
        if n == 2 and a == base: return v
        return (v >> 8) if a == base + 1 else v & 0xFF
    def read(self, a, n):
        base = a & ~1
        if base in self.CUR: return self._ret(0x8000 + self.CUR_SIGN * self.Gi * self.currents()[self.CUR[base]], a, base, n)
        if base in self.VOLT:
            d = self.duties(); return self._ret(0x8000 if d is None else self.Vb0 + self.Vspan * d[self.VOLT[base]], a, base, n)
        if base in (self.TQ, self.TQ2):
            import struct
            off = struct.unpack_from('<h', self.c._ram, 0x3FF4000 + 0x5AA4 - 0x3FF0000)[0]
            main = 0x8000 + off + self.twist()
            # 12-01: dual-channel torque sensor. Sub = ADC1 ch7 (0x3FFF270 -> 0x5634), complement of the main channel; FUN_BBF0
            # faults 0x1C when main + sub - 0x10000 leaves +-6554 for 10 checks (bench had sub fixed at 0x8000 -> 0x1C on any real hand torque)
            return self._ret(main if base == self.TQ else 0x10000 - main, a, base, n)
        return None
