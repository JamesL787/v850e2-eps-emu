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
import os, sys, collections, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'accord9g'))
os.environ.setdefault('A9G_BOOT', os.environ.get('CRV_FLASH', ''))   # accord9g/mkemu reads it at import
import _paths
FLASH = _paths.need('CRV_FLASH')
import emu, mkemu, bootrun, irq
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
        fn = box['fn']; dma = c._dma = DMA(c)
        def periph(a, n, w, v):
            a26 = a & 0x03FFFFFF
            if not w and a26 in (0x3FFF30E, 0x3FFF31E, 0x3FFF32E, 0x3FFF33E):      # DCHCn: a read clears TC
                val = fn(a, n, w, v); c._regs[a26] = c._regs.get(a26, 0) & 0x7F; dma.check(fn); return val
            if not w and a26 == 0x3FFF1B2 and c._regs.get(0x3FFF6E0, 0) & 0x80:    # power-up DMA check polls DMA0IC
                k = c._tz1poll = getattr(c, '_tz1poll', 0) + 1                     # while TZ1 runs: compare due on poll 125
                if k == 125: c._regs[0x3FFF196] = c._regs.get(0x3FFF196, 0x47) | 0x80
            elif w and a26 == 0x3FFF6E0: c._tz1poll = 0
            r = fn(a, n, w, v); dma.check(fn); return r
        c.set_periph(periph); return c
    emu.mk = mk_dma
    try: c, forced = bootrun.boot(p, verbose=False)
    finally: emu.mk = mk0
    if forced: raise SystemExit('boot needed overrides on a native image: %s' % forced)
    if c.s.pc != mkemu.ENTRY_FROM: raise SystemExit('did not reach the application: %s pc %05x' % (c.status_str(), c.s.pc))
    if verbose: print('application entry 0x%X at step %d, no boot overrides' % (c.s.pc, c.s.steps))
    return c, ee

def run(c, ms, chunks=20):
    """run ms of emulated time, interrupts delivered every 1/chunks ms (1 ms chunks give a false task-overrun fault 0x2E,
    not yet explained); returns (fault-log codes [(ms, code, lp)], stop or None, irq log)"""
    faults, dl = [], []
    c.set_stops([FAULT_LOG, FATAL, WDT_WAIT])
    for _ in range(ms * chunks):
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
    faults, stop, dl = run(c, ms, ch)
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
