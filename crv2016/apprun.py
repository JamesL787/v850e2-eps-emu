"""2015-16 CR-V EPS (39980 board family, uPD70F3413 V850ES/FG2) application, run NATIVELY on the accord9g/ board model.
The CR-V image carries its own boot, loader and application, so nothing is composited and no boot check is overridden:
the boot calls the application at 0x180C as on the car.

What differs from accord9g/ (everything else is the accord9g/ harness unchanged):
  - interrupt vectors: the four interrupt sources the harness delivers (10, 14 = ADC end, 73 = control tick, 76) go to
    this application's own stubs, decoded from its vector table
  - two power-up clock cross-checks (same count-window stand-in mechanism as emu.TMR)
  - a DMA controller model: this application moves the three motor PWM duties from RAM to the timer compare registers by
    DMA channel 0 on every PWM period, and checks the DMA registers at power-up and in a periodic task

Addresses are for the application version the model was built on (39990-T0A-A200); check them against your image.

Input (YOUR file; nothing proprietary ships in this repository):
  CRV_FLASH   plain flash read of the EPS (boot 0x0-0x17FF, application 0x1800-0x37FFF, loader 0x38000+)
  EE          optional EEPROM image (default: blank 25xx part)
Usage:  python3 crv2016/apprun.py [ms] [chunks_per_ms]"""
import os, sys, collections, time, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'accord9g'))
os.environ.setdefault('A9G_BOOT', os.environ.get('CRV_FLASH', ''))   # accord9g/mkemu reads it at import
import _paths
FLASH = _paths.need('CRV_FLASH')
import emu, mkemu, bootrun, irq
from power_stage import PowerStage, Motor, P3 as P3_ADDR
import can_rx
from eeprom25 import EEPROM25

GP = 0x3FF4000
VECTORS = {10: 0x16CF4, 14: 0x16DC0, 73: 0x16E8C, 76: 0x16F68}   # interrupt source -> this app's handler stub
FAULT_LOG, FATAL, WDT_WAIT = 0x1EA30, 0x1ECA0, 0x1FE24           # fault-log call (code in r6), fatal path, watchdog wait

# power-up clock cross-checks (stand-ins): interrupt flag register -> (timer control register, poll count that sets it)
CLOCK_CHECKS = {0x3FFF196: (0x3FFF6E0, 125),   # TZ1 compare flag vs timer 0x6E0; the app accepts 93..157 polls
                0x3FFF19C: (0x3FFF6C0, 25)}    # second flag of timer 0x6C0; the app accepts 18..32 polls

class DMA:
    """V850ES/FG2 DMA controller (user's manual U17666, DMA chapter), channels 0-3 at 0xFFFFF300 + 0x10*n:
    +0 DTFR trigger (interrupt factor code), +2 DADC (b7:6 size, b5:4 source dir, b3:2 dest dir, b1 TM: 1 = single-step,
    i.e. all DTCR units per trigger), +4 DTCR count (0 = 4096), +6/+8 DDAR L/H, +A/+C DSAR L/H, +E DCHC (b0 EN, b3 MLE,
    b7 TC, TC cleared by a read). Address and count registers read back their programmed values while the channel is idle,
    so a transfer does not change them (the application checks them). On completion: TC set, EN cleared unless MLE,
    the channel's completion interrupt flag raised."""
    BASE = 0x3FFF300
    TRIG_IC = {56: 0x3FFF196}                                       # trigger factor 56 (INTTZ1CM) -> its flag register
    DONE_IC = {0: 0x3FFF1B2, 1: 0x3FFF1B4, 2: 0x3FFF1B6, 3: 0x3FFF1B8}
    def __init__(s, c): s.c = c; s.prev = {}; s.count = collections.Counter()
    def w16(s, a): r = s.c._regs; return r.get(a, 0) | r.get(a + 1, 0) << 8
    def fire(s, ch, rw):
        r = s.c._regs; b = s.BASE + 0x10 * ch; dadc = s.w16(b + 2); size = {0: 1, 1: 2, 2: 4}[dadc >> 6 & 3]
        cnt = s.w16(b + 4) or 4096; n = cnt if dadc & 2 else 1
        dst = (s.w16(b + 8) << 16 | s.w16(b + 6)) & 0x03FFFFFF
        src = (s.w16(b + 0xC) << 16 | s.w16(b + 0xA)) & 0x03FFFFFF
        step = lambda d: {0: size, 1: -size}.get(d, 0)
        for _ in range(n):
            rw(dst, size, True, rw(src, size, False, 0))
            src += step(dadc >> 4 & 3); dst += step(dadc >> 2 & 3); cnt -= 1
        s.count[ch] += 1
        if cnt <= 0:
            dchc = s.w16(b + 0xE) | 0x80
            if not dchc & 8: dchc &= ~1
            r[b + 0xE] = dchc & 0xFF
            r[s.DONE_IC[ch]] = r.get(s.DONE_IC[ch], 0x47) | 0x80
    def check(s, rw):
        """fire each enabled channel on the rising edge of its trigger's interrupt flag"""
        r = s.c._regs
        for ch in range(4):
            b = s.BASE + 0x10 * ch
            if not r.get(b + 0xE, 0) & 1: continue
            ic = s.TRIG_IC.get(r.get(b, 0) & 0x7F)
            if ic is None: continue
            now = r.get(ic, 0) & 0x80
            if now and not s.prev.get((ch, ic)): s.fire(ch, rw)
            s.prev[(ch, ic)] = now

# ADC inputs. The application copies its conversions into a 20-entry array (0x3FF9070, passed to FUN_11B54):
# [0..9] = ADC0 ch0..9, [10] unused, [11..19] = ADC1 ch0..8. Default presets below are the levels of a running unit
# (raw, 12-bit left-aligned); the application's own scalings of these reproduce the values that unit computed
# (e.g. ADC0 ch6 0xA2D0 -> 9949 mV switched stage supply, ADC0 ch7 0x4920 -> 2713 mV phase, ADC1 ch8 0x29B0 -> 527 mV).
# Override with ADC_PRESET / your own read. Known channels:
#   ADC0 ch1 / ADC1 ch1 = resolver sin / cos (Resolver), ADC0 ch6 = switched stage supply (StageSupply),
#   ADC0 ch7, ADC1 ch6, ADC1 ch7 = phase voltages (must stay < 0.3*supply + 0.4 V while the bridge is idle: sequencer
#   step 6 FUN_1CC68, fault 0x1D), ADC1 ch8 -> 0x3FF8FEA (over-voltage check >= 15.0 V, FUN_19E10, fault 0x57).
ADC0 = [0x80C0, 0x4050, 0x7F80, 0x7690, 0x9E40, 0x66B0, 0xA2D0, 0x4920, 0x7640, 0x0210]
ADC1 = [0x7FA0, 0x9F40, 0x7F10, 0x8060, 0x8000, 0xCC80, 0x4930, 0x48E0, 0x29B0, 0x8000]
ADC_PRESET = {**{0x3FFF222 + 2 * i: v for i, v in enumerate(ADC0)}, **{0x3FFF262 + 2 * i: v for i, v in enumerate(ADC1)}}

class StageSupply:
    """Switched power-stage supply stand-in: port P2 bit 5 (0xFFFFF402, set after sequencer step 5) switches it; ADC0 ch6
    (0x3FFF22E) reads it as 0x3FF8FDE = raw * 7819/32768 mV. Off it must fall to <= 6.0 V within 500 ticks (sequencer step 3,
    FUN_1D83C, fault 0x06); on it must stay inside 4.0..12.0 V (FUN_11D68 via FUN_1B2E0, fault 0x3A). Instant switching;
    on level = a running unit (0xA2D0, 9.95 V)."""
    ADC, PORT, BIT = 0x3FFF22E, 0x3FFF402, 0x20
    def __init__(s, regs, on_raw=0xA2D0): s.regs, s.on_raw = regs, on_raw
    def on(s): return bool(s.regs.get(s.PORT, 0) & s.BIT)
    def mv(s): return (s.on_raw if s.on() else 0) * 7819 / 32768
    def read(s, a, n):
        v = s.on_raw if s.on() else 0
        return (v >> 8 if a & 1 else v) & 0xFF if n == 1 else v

class RefMon:
    """Switched reference read back on both converters (a cross-check of ADC0 against ADC1): port P2.6 (0xFFFFF402 b6,
    copied to 0x3FF8FC7) selects ~4.0 V / ~2.0 V; ADC0 ch5 -> 0x3FF9002 and ADC1 ch5 -> 0x3FF9004 (mV = raw * 5000/65536).
    FUN_1A8E0 raises fault 0x45 if the two differ by >= 100 mV or 0x3FF9002 is >= 200 mV off 4000 (P2.6 = 1) / 2000 (P2.6 = 0).
    Levels = the two values seen on a running unit (0xCC80 = 3994 mV, 0x66B0 = 2005 mV)."""
    CH, PORT, BIT = (0x3FFF22C, 0x3FFF26C), 0x3FFF402, 0x40
    def __init__(s, regs, hi=0xCC80, lo=0x66B0): s.regs, s.hi, s.lo = regs, hi, lo
    def read(s, a, n):
        v = s.hi if s.regs.get(s.PORT, 0) & s.BIT else s.lo
        return (v >> 8 if a & 1 else v) & 0xFF if n == 1 else v

class Resolver:
    """Motor position sensor stand-in: ADC0 ch1 (0x3FFF224) = sin, ADC1 ch1 (0x3FFF264) = cos, around mid-scale 0x8000
    (the same result registers the accord9g/ motor-sensor model uses). Driven only while the excitation timer runs with
    its output on (TAA0: 0xFFFFF600 b7 CE and 0xFFFFF603 b2): the power-up zero calibration (FUN_10E54) switches the
    output off and needs both channels at mid-scale (29189..36543), else fault 0x0C after 4 tries. Amplitude check
    (sin^2+cos^2)>>17 in 806..6276 (fault 0x78); amplitude 18139 gives 2510. Set .theta (rad) to turn the rotor."""
    SIN, COS = 0x3FFF224, 0x3FFF264
    # centres = typical calibrated zero offsets (0x3FF8F10 / 0x3FF8F14), amplitude = typical |(sin, cos) - centre|
    def __init__(s, regs, amp=18139, c_sin=0x7F90, c_cos=0x7F50): s.regs, s.amp, s.c, s.theta = regs, amp, {0x3FFF224: c_sin, 0x3FFF264: c_cos}, 0.0
    def on(s): return s.regs.get(0x3FFF600, 0) & 0x80 and s.regs.get(0x3FFF603, 0) & 4
    def read(s, a, n):
        k = a & ~1; f = math.sin if k == s.SIN else math.cos
        v = s.c[k] + (int(round(s.amp * f(s.theta))) if s.on() else 0)
        v = max(0, min(0xFFF0, v)) & 0xFFF0                                       # 12-bit result, left-aligned (results come in 0x10 steps)
        return (v >> 8 if a & 1 else v) & 0xFF if n == 1 else v

class CrvStage(PowerStage):
    """CR-V drive stage on top of the accord9g/ kick/echo model (kick P3.5, echo on interrupt 10, monitors P6.4 / P6.6).
    STAND-IN inferred from the power-up checks, not from a schematic:
    - Bridge outputs: 0xFFFFF542 b2/b4/b6 = high-side enables, 0xFFFFF543 b0/b2/b4 = low-side enables, each with a
      static-level bit above it (accord9g/ power_stage.bridge_on). FUN_12084 / FUN_12EA8 (0x3FF8ECF = 1) takes one low
      side off timer control and holds it on (0xFFFFF543 b5 set, b4 clear).
    - Motor relay: coil PWM on 0xFFFFF70C / period 0xFFFFF6CC (FUN_1295C ramps 50 % -> 100 %, 0x3FF8FC0 = 1 when held).
      Contacts closed at >= 50 % duty. (ADC1 ch4 -> 0x3FF8FF6 is NOT the coil node: FUN_19C90 wants it within ~3 V of
      the battery readings whatever the coil does, fault 0x58; it keeps its preset.)
    - Phase taps ADC0 ch7, ADC1 ch6, ADC1 ch7 sit on the motor side of the relay: bias (~2.7 V) with the relay open,
      pulled to ~0 V through the motor when it is closed and a low side is held on.
      Step 11 FUN_1C41C (relay open, low side held): ADC1 ch7 must stay >= 1000 mV (relay not welded, fault 0x22);
      steps 15 / 16 FUN_1D3DC / FUN_1D564 (relay closed, low side held): ADC0 ch7 / ADC1 ch6 must fall <= 1000 mV
      (relay conducts, faults 0x09 / 0x08).
    - P6.4 low from stage enable P3.0 until a held low side has been released (step 11: low, then high again)."""
    F542, F543, PH = 0x3FFF542, 0x3FFF543, (0x3FFF230, 0x3FFF26E, 0x3FFF270)
    COIL, PERIOD = 0x3FFF70C, 0x3FFF6CC
    CHARGE = 2
    def __init__(s, c):
        super().__init__(c); s.ready = False; s.force_t = None
    def _r16(s, a): r = s.c._regs; return r.get(a, 0) | r.get(a + 1, 0) << 8
    def duty(s): return min(1.0, s._r16(s.COIL) / (s._r16(s.PERIOD) + 1))
    def relay(s): return s.duty() >= 0.5
    def low_held(s):
        r = s.c._regs.get(s.F543, 0); return any(r & (2 << k) and not r & (1 << k) for k in (0, 2, 4))
    def _update(s):
        c = s.c; en = c._regs.get(P3_ADDR, 0) & 1; f = s.low_held()
        if not en: s.ready = False
        if f:
            if s.force_t is None: s.force_t = c.s.cycles
        else:
            if en and s.force_t is not None and c.s.cycles - s.force_t >= s.CHARGE * irq.MS: s.ready = True
            s.force_t = None
        return en, f
    def read_p6(s, base):
        # P6.4 / P6.6 high while kick echoes arrive (Accord rule), but P3 b3 / b4 do NOT pull them low on this board:
        # in step 11 P3 = 0x9B (enable + b3 + b4) and the firmware waits for P6.4 high; a running unit at step 13 has
        # 0x3FF8FC8 = FC9 = 0 with the enable on.
        en, f = s._update(); u = 1 if s.up() else 0
        a = u and (not en or s.ready); b = u
        return (base & 0x0F) | (int(a) << 4) | ((0 if s.scs else 1) << 5) | (int(b) << 6) | (s.ig << 7)
    def phase(s, raw):
        en, f = s._update()
        return 0x2660 if f and s.relay() else raw                   # 0x2660 ~ 0 mV on the 10000/32768 - 3000 scale

class MotorCurrent(Motor):
    """The accord9g/ motor model (power_stage.Motor: same bridge timer 0xFFFFF540/558/55A-E, P3.0 enable, six-output
    enable rule, L/R lag, back-EMF, Park frame, Steer2M plant hookup) with this board's sensing:
      three phase-current senses ADC0 ch2 / ADC1 ch3 / ADC1 ch2 -> 0x3FF8E5E / E62 / E66 (FUN_11868 / 11618 / 1176C:
      (raw - learned offset 0x3FF8F20/22/24) * trim * 0x2599 >> 14); their sum is checked (FUN_19EF4, fault 0x56)
      bus current ADC1 ch8 -> 0x3FF8FEA: (raw - 0x268B) * 0xA7D6 >> 16, 527 at rest; sequencer step 21 (FUN_1C800)
      applies a test vector and needs >= 2000 (fault 0x20)
    and the motor relay in series (no current with the relay open). Resolver theta drives the Park frame.
    ASSUMPTIONS, not verified on a car: 0.01 A per firmware count on both conversions; R = 20 mOhm; which phase each
    sense sees (CRV_CUR_MAP, duty index per channel) and its polarity (CRV_CUR_SIGN)."""
    CUR = None; OUTEN = True
    # Park frame (model alpha along the phase of duty index 0), measured with the rotor held still at several resolver
    # angles (slope 1 in every case: the resolver angle is already electrical):
    #   step-21 test vector (FUN_1C800; a power-up test that must not turn the wheel, so taken as the pure d axis):
    #     current at theta + 5.67 rad (77 A)
    #   positive assist command: current at theta + 4.18 rad, i.e. 85 deg from the test vector (a small d share)
    # Model q (= t + pi/2) is put 90 deg behind the test vector: t = theta + 5.67 - pi = theta + 2.53. An offset fitted on
    # the assist current instead (2.61) leaks ~6 A of q into the test vector and the free rotor fails step 21.
    PH = (0, 1, 2); TH_SIGN = 1.0; TH_OFF = float(os.environ.get('CRV_TH_OFF', '2.53'))
    TQ_MAIN, TQ_SUB = 0x3FFF222, 0x3FFF262          # torque sensor main / sub (complementary), see CrvSteer
    SENSE_CH = (0x3FFF226, 0x3FFF268, 0x3FFF266); BUS = 0x3FFF272
    PH_GAIN, BUS_GAIN, UNIT = 0x2599 / 16384 * 1.02, 0xA7D6 / 65536, 0.01
    def __init__(s, c, stage, supply, R=0.020):
        super().__init__(c, Gi=1.0); s.ps, s.sup, s.R = stage, supply, R
        m = tuple(int(x) for x in os.environ.get('CRV_CUR_MAP', '0,1,2').split(','))
        s.CUR = dict(zip(s.SENSE_CH, m)); s.CUR_SIGN = float(os.environ.get('CRV_CUR_SIGN', '1'))
        c._msensor = c._resolver                                                   # Park frame angle = resolver theta
    def read(s, a, n):
        """accord9g/emu.py routes the Accord's ADC channels to c._motor.read; on this board those are other signals, so
        return the register as is (this board's senses are handled by read_crv from the application hook)."""
        r = s.c._regs; k = a & ~1; v = r.get(k, 0) | r.get(k + 1, 0) << 8
        return (v >> 8 if a & 1 else v) & 0xFF if n == 1 else v
    def iq(s):
        """q-axis current in amps (the plant's motor torque input)"""
        return super().iq() / s.Gi * s.amps_per_duty() if s.Gi else 0.0
    def duties(s):
        return super().duties() if s.ps.relay() else None
    def amps_per_duty(s): return s.sup.mv() / 1000.0 / s.R
    def amps(s):
        d = s.duties(); i = [x * s.amps_per_duty() for x in s.currents()]
        return i, (max(0.0, sum(x * y for x, y in zip(d, i))) if d else 0.0)
    def read_crv(s, a, raw):
        if a in (s.TQ_MAIN, s.TQ_SUB):
            st = getattr(s.c, '_steer', None); t = st.twist_raw() if st is not None else 0.0
            return int(max(0, min(0xFFF0, raw + (t if a == s.TQ_MAIN else -t)))) & 0xFFF0
        i, ib = s.amps()
        v = raw + (ib / s.UNIT / s.BUS_GAIN if a == s.BUS else s.CUR_SIGN * i[s.CUR[a]] / s.UNIT / s.PH_GAIN)
        return int(max(0, min(0xFFF0, v))) & 0xFFF0

import steer2m
class CrvSteer(steer2m.Steer2M):
    """accord9g/ 2-mass steering plant (steer2m.Steer2M on clarity_plant2, torques in that plant's command counts) on
    this board: motor torque = KI * q-axis current (A, MotorCurrent.iq), rotor angle -> resolver theta (E electrical
    radians per wheel radian), bar twist -> torque sensor main ADC0 ch0 (+) / sub ADC1 ch0 (-) in raw counts (Gts per
    plant sensor count). Firmware torque: 4-sample mean of the main channel -> 0x3FF8C70 (raw - 0x8000) and 0x3FF8C68.
    PLACEHOLDERS (no CR-V fit yet): KI, Gts, E, ke and the plant constants (Clarity fit). Driver hand torque: .driver
    (plant sensor counts). .v (m/s) follows the vehicle speed you feed."""
    def __init__(s, c, kph=0.0, KI=110.9, Gts=0.5, E=60.0, th_e0=None, ke=0.0003, params=None):
        th0 = c._resolver.theta if th_e0 is None else th_e0
        super().__init__(c, kph=kph, Ku=0.0, ke=ke, E=E, th_e0=th0, Gts=Gts, params=params, KI=KI)

class SubLink:
    """Stand-in for the on-board monitor microcontroller on the clocked serial link (CSIB0, DMA driven): DMA ch1 sends the
    main frame from RAM 0x3FFA7DC (halfword per byte) to 0xFFFFFA08; DMA ch2 receives 5 bytes into 0x3FFA7D0 and raises
    DMA2IC (0xFFFFF1B6 b7), which FUN_268E8 polls. Main frame byte 0 = seq (0x3FF9B26) << 4 | mode << 1. Reply checked by
    FUN_26868: byte 4 = ~(sum of bytes 0..3), (reply seq + 1) & 0xF == main's current seq (the sub answers the previous
    frame), byte 0 b3/b2/b0 = status flags (0x3FF8E9B/E9C/E99), byte 1 -> 0x3FF8E98, byte 2 -> 16-slot table 0x3FF9B0C
    indexed by seq (the sub streams an ID string there; filled with '?' here). The sub reads the stage monitors itself:
    b2 must equal 0x3FF8FC8 (P6.4) and b3 0x3FF8FC9 (P6.6), else fault 0x0D (FUN_18E98) -> mirrored. b0 / byte 1 = 0 (as on a running unit).
    Without valid replies 0x3FF8E96 = 1 and the stage-feedback interlock raises fault 0x46 (FUN_1A7A0)."""
    TX, RX, DMA2IC, DCHC1, SEQ = 0x3FFA7DC, 0x3FFA7D0, 0x3FFF1B6, 0x3FFF31E, 0x3FF9B26
    def __init__(s, c, ident=b'?' * 16): s.c, s.ident, s.n = c, ident, 0
    def exchange(s):
        c = s.c; seq = c.read(s.SEQ, 1) & 0xF   # the DMA buffer holds bytes 1..4; byte 0 goes to the TX register directly
        rs = seq                                   # main checks one frame later, after bumping its seq: (rs + 1) & 0xF == seq then
        mon = (c.read(0x3FF8FC9, 1) & 1) << 3 | (c.read(0x3FF8FC8, 1) & 1) << 2    # sub reads the same stage monitors
        f = [rs << 4 | mon, 0, s.ident[rs], 0]; f.append((sum(f) & 0xFF) ^ 0xFF)
        for i, b in enumerate(f): c.write(s.RX + 2 * i, 2, b)
        c._regs[s.DMA2IC] = c._regs.get(s.DMA2IC, 0x47) | 0x80; s.n += 1

class CanRx(can_rx.RX):
    """CAN receive into the CR-V application: the accord9g/ model (receive-history register 0x3FEE060, buffer m at
    0x3FEE100 + 0x20 m, Honda checksum + 2-bit counter filled in by can_rx.honda) with this application's mailbox map.
    Mailbox m = slot m of the ID table at ROM 0x4C40; RX handlers at ROM 0x4CB8 (polled by FUN_27940). Every handler
    validates with FUN_1F168: checksum = nibble sum seeded with nibblesum(ID) + 8, counter (last byte b5:4) must change.
    A missing ID sets its receive-timeout flag 0x3FF8F5C + m (FUN_1F2A4); with LKAS configured a missing 0x194 is
    logged as fault 0x7A."""
    MAILBOX = {0x158: 0, 0x17C: 1, 0x324: 2, 0x091: 3, 0x156: 4, 0x1EA: 5, 0x1A4: 6, 0x1D0: 7, 0x194: 8,
               0x1B0: 13, 0x13C: 14, 0x1A6: 15}
    def push(s, cid, payload):
        saved = can_rx.MAILBOX; can_rx.MAILBOX = s.MAILBOX
        try: super().push(cid, payload)
        finally: can_rx.MAILBOX = saved

# Default receive set for CAN config 0x01 (slots 0-8): period ms, payload (last byte's counter / checksum bits are filled in).
# Contents are placeholders (zero) except where noted; only the framing is known to be right.
def frames(lkas=None, kph=0.0, rpm=0):
    """lkas: None = no 0x194; else (torque12, byte2) -> 0x194 STEERING_CONTROL payload (parser FUN_336E8: torque =
    signed 12 bits from byte 0 + byte 1 b7:4, byte 2 & 0x87).
    kph -> 0x158 bytes 0-1 and 4-5 (0.01 km/h, big-endian; FUN_1F678 takes bytes 4-5 -> 0x3FF9488).
    rpm -> 0x17C bytes 2-3 (engine speed, big-endian -> 0x3FF948A -> 0x3FF8C94).
    The drive stage powers up (sequencer step 13 -> 14, FUN_23224) once engine speed >= 300 or vehicle speed
    >= 10 km/h, and powers down below 100 rpm and 4 km/h."""
    v = max(0, min(30000, int(round(kph * 100)))); e = max(0, min(0xFFFF, int(rpm)))
    t = {0x158: (10, bytes([v >> 8, v & 0xFF, 0, 0, v >> 8, v & 0xFF, 0, 0])), 0x17C: (10, bytes([0, 0, e >> 8, e & 0xFF, 0, 0, 0, 0])), 0x324: (100, bytes(8)), 0x091: (10, bytes(8)),
         0x156: (10, bytes(6)), 0x1EA: (20, bytes(8)), 0x1A4: (20, bytes(8)), 0x1D0: (20, bytes(8))}
    if lkas is not None:
        tq, b2 = lkas; tq &= 0xFFF
        t[0x194] = (10, bytes([tq >> 4, (tq & 0xF) << 4, b2, 0]))
    return t

class FCANGlobal:
    """aFCAN module registers (manual U17666, CAN chapter) at 0x3FEE000: C0GMCTRL +0x00, C0CTRL +0x50, C0IE +0x56 are
    set/clear registers (write: high byte sets, low byte clears; read: state), C0INTS +0x58 is clear-only.
    C0GMCTRL reads GOM (b0), EFSD (b1) and MBON (b15, follows GOM). Mode changes complete at once (no bus timing).
    accord9g/ leaves these as plain read-back registers; the CR-V application polls C0CTRL.OPMODE after writing 0x7F
    (clear all modes) and raises fault 0x37 if it never reads 0."""
    BASE = 0x3FEE000
    def __init__(s): s.st = {0x00: 0, 0x50: 0, 0x56: 0, 0x58: 0}
    def access(s, a, n, w, v):
        off = a - s.BASE
        if off & ~1 not in s.st: return None
        k = off & ~1
        if not w:
            r = s.st[k] | ((s.st[k] & 1) << 15 if k == 0 else 0)
            return (r >> 8 if off & 1 else r) & 0xFF if n == 1 else r
        v = (v << 8 if off & 1 else v) & 0xFFFF if n == 1 else v & 0xFFFF
        if k == 0x58: s.st[k] &= ~v & 0xFFFF
        else: s.st[k] = (s.st[k] & ~(v & 0xFF) | (v >> 8)) & 0xFFFF
        return True

def mk(ee_path=None, verbose=True):
    """boot the CR-V image to its application entry; returns (cpu, eeprom)"""
    irq.VEC2STUB.clear(); irq.VEC2STUB.update(VECTORS)
    mkemu.ENTRY_TO = mkemu.ENTRY_FROM                                # no redirect: the app's own entry
    emu.TMR.update(CLOCK_CHECKS); emu.TMR_CTL.clear()
    for ic, (ctl, _) in emu.TMR.items(): emu.TMR_CTL.setdefault(ctl, []).append(ic)
    ee = EEPROM25(data=open(os.path.expanduser(ee_path), 'rb').read()) if ee_path else EEPROM25()
    img = bytearray(open(FLASH, 'rb').read()); img += b'\xff' * (0x40000 - len(img))
    p = _paths.out('crv2016_flash.bin'); open(p, 'wb').write(img)
    mk0, sp0, box = emu.mk, emu.v850.CPU.set_periph, {}
    def capture(self, fn): box['fn'] = fn; return sp0(self, fn)
    def mk_dma(image, eeprom=None):
        emu.v850.CPU.set_periph = capture
        try: c = mk0(image, ee)
        finally: emu.v850.CPU.set_periph = sp0
        fn = box['fn']; dma = c._dma = DMA(c); fcan = c._fcan = FCANGlobal()
        for a, v in ADC_PRESET.items(): c._regs[a], c._regs[a + 1] = v & 0xFF, v >> 8
        res = c._resolver = Resolver(c._regs); sup = c._supply = StageSupply(c._regs); ref = c._refmon = RefMon(c._regs)
        # power stage: same interface as the Accord board, so accord9g/power_stage.PowerStage is used unchanged. Kick = P3.5
        # (0xFFFFF406 b5, toggled by FUN_128E0), echo = interrupt 10 (FUN_261D8 counts; FUN_26260 wants 3..5 edges per
        # 8 ticks -> 0x3FF8ED7), stage feedback P6.4 / P6.6 low before kicking (0x3FF8ED3/ED4 -> 0x3FF8ED6 starts the kick),
        # high while echoes arrive (0x3FF8FC8/FC9 = 0, sequencer step 8 FUN_1D170, fault 0x0B); P6.7 = ignition (0x3FF8ED5).
        ps = CrvStage(c); sub = c._sublink = SubLink(c); mc = c._motorcur = MotorCurrent(c, ps, sup)
        def periph(a, n, w, v):
            a26 = a & 0x03FFFFFF
            if not w and (a26 & ~1) in (Resolver.SIN, Resolver.COS): return res.read(a26, n)
            if not w and (a26 & ~1) == StageSupply.ADC: return sup.read(a26, n)
            if not w and (a26 & ~1) in RefMon.CH: return ref.read(a26, n)
            if not w and (a26 & ~1) in CrvStage.PH:
                v = ps.phase(ps._r16(a26 & ~1))
                return (v >> 8 if a26 & 1 else v) & 0xFF if n == 1 else v
            if not w and (a26 & ~1) in MotorCurrent.SENSE_CH + (MotorCurrent.BUS, MotorCurrent.TQ_MAIN, MotorCurrent.TQ_SUB):
                k = a26 & ~1; v = mc.read_crv(k, ps._r16(k)); return (v >> 8 if a26 & 1 else v) & 0xFF if n == 1 else v
            if 0x3FEE000 <= a26 < 0x3FEE060:
                r = fcan.access(a26, n, w, v)
                if r is not None: return 0 if w else r
            if not w and a26 in (0x3FFF30E, 0x3FFF31E, 0x3FFF32E, 0x3FFF33E):      # DCHCn: a read clears TC
                val = fn(a, n, w, v); c._regs[a26] = c._regs.get(a26, 0) & 0x7F; dma.check(fn); return val
            if not w and a26 == 0x3FFF1B2 and c._regs.get(0x3FFF6E0, 0) & 0x80:    # power-up DMA check polls DMA0IC
                k = c._tz1poll = getattr(c, '_tz1poll', 0) + 1                     # while TZ1 runs: compare due on poll 125
                if k == 125: c._regs[0x3FFF196] = c._regs.get(0x3FFF196, 0x47) | 0x80
            elif w and a26 == 0x3FFF6E0: c._tz1poll = 0
            if w and a26 == 0x3FFF6E1 and n == 1 and v & 0x40:                   # TZ1 CTL1 b6 = software trigger (EST):
                r = fn(a, n, w, v & ~0x40)                                           # starts the timer, always reads 0 (FUN_28B28
                # read-back check, fatal 0x70). Running state re-arms this one-shot every tick; its compare match
                # (INTTZ1CM, flag 0xFFFFF196) triggers DMA ch0, which moves the three PWM duties 0x3FF9064.. to the
                # bridge timer compare registers 0xFFFFF55A/55C/55E. Modelled as an immediate match.
                # Power-up uses of the same start: clock check (DMA ch0 off, flag polled, CLOCK_CHECKS) and the DMA check
                # (first ch0 transfer, compare due on poll 125, below) keep their own models.
                if c._regs.get(0x3FFF30E, 0) & 1 and dma.count[0] >= 1:
                    c._regs[0x3FFF196] = c._regs.get(0x3FFF196, 0x47) & 0x7F; dma.check(fn)
                    c._regs[0x3FFF196] |= 0x80; dma.check(fn)
                return r
            if w and a26 == SubLink.DCHC1 and v & 1:                              # main starts a link transfer
                r = fn(a, n, w, v); sub.exchange(); return r
            r = fn(a, n, w, v); dma.check(fn); return r
        c.set_periph(periph); return c
    emu.mk = mk_dma
    try: c, forced = bootrun.boot(p, verbose=False)
    finally: emu.mk = mk0
    if forced: raise SystemExit('boot needed overrides on a native image: %s' % forced)
    if c.s.pc != mkemu.ENTRY_FROM: raise SystemExit('did not reach the application: %s pc %05x' % (c.status_str(), c.s.pc))
    if verbose: print('application entry 0x%X at step %d, no boot overrides' % (c.s.pc, c.s.steps))
    return c, ee

def run(c, ms, chunks=20, feed=None):
    """run ms of emulated time, interrupts delivered every 1/chunks ms (1 ms chunks give a false task-overrun fault 0x2E,
    not yet explained); feed = frame table (frames()) pushed into CanRx once per emulated ms, or a callable(c, ms) that
    returns one; returns (fault-log codes [(ms, code, lp)], stop or None, irq log)"""
    faults, dl = [], []
    c.set_stops([FAULT_LOG, FATAL, WDT_WAIT])
    rx = getattr(c, '_canrx', None) or CanRx(c) if feed is not None else None
    for k in range(ms * chunks):
        if rx is not None and k % chunks == 0:
            t_ms = int(c.s.cycles // irq.MS); c._ms = t_ms
            can_rx.tick(rx, t_ms, feed(c, t_ms) if callable(feed) else feed)
        irq.run(c, irq.MS // chunks, log=dl)
        if c.s.status != 1: continue
        t = c.s.cycles / irq.MS
        if c.s.pc == FAULT_LOG:
            faults.append((t, c.s.r[6] & 0xFF, c.s.r[31])); c.s.status = 0; c.step(); continue
        return faults, ('%s at %05x (lp %05x), %.1f ms' % ('fatal' if c.s.pc == FATAL else 'watchdog wait', c.s.pc, c.s.r[31], t)), dl
    return faults, None, dl

if __name__ == '__main__':
    ms = int(sys.argv[1]) if len(sys.argv) > 1 else 1500
    ch = int(sys.argv[2]) if len(sys.argv) > 2 else 20
    c, ee = mk(os.environ.get('EE')); t0 = time.time()
    feed = frames() if os.environ.get('RX', '1') == '1' else None       # RX=0: no CAN receive (timeouts)
    faults, stop, dl = run(c, ms, ch, feed)
    print('emulated %.1f ms in %.0f s host; %s' % (c.s.cycles / irq.MS, time.time() - t0, stop or 'no fatal stop'))
    for t, code, lp in faults: print('  fault 0x%02X at %.1f ms (caller %05x)' % (code, t, lp))
    recent = collections.Counter(n for cy, n in dl if cy > c.s.cycles - irq.MS * 100)
    print('interrupts in the last 100 ms:', dict(recent), '; DMA transfers:', dict(c._dma.count))
    by = collections.defaultdict(list)
    for cy, m, cid, dlc, d in c._can.tx: by[cid].append((cy, d))
    print('CAN TX:', 'none' if not by else '')
    for cid in sorted(by):
        L = by[cid]; per = (L[-1][0] - L[0][0]) / max(1, len(L) - 1) / irq.MS
        print('  0x%03x n=%4d period %.1f ms last %s' % (cid, len(L), per, L[-1][1].hex()))
