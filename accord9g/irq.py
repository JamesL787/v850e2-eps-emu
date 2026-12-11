"""Interrupt delivery for the T2F app on the T0A boot (emulation only). The T0A boot's vector table points at A200's stubs, so
vectors are delivered straight to the T2F stub (core v850_irq(code, stub)). Vector map INFERRED (see README): sources raise the
IF flag (b7) of their IC register; an unmasked (MK b6 = 0) flagged source is delivered when PSW.ID = 0, IF cleared on delivery. Priority: xxIC PR level (b2-0) then n; a running handler of level p blocks levels >= p (in-service
stack follows the core's ISR depth, which drops on RETI).
Periodic sources are clocked in emulator cycles, 1 timer count = 1 cycle (fXX = CPU clock assumed)."""
import emu
# TIMING (settled 12-01 from the T2F route): EPS 0x18E is sent every 40 ticks (FUN_F80E/F8CA dividers) and comes out at 100 Hz on
# the car (current field tracks driver torque, counter +1 per frame) -> tick = 0.25 ms. With the 15750-count tick timer that puts
# the timers at 63 MHz; the engine constant agrees (K = 118125000 = 30 x 63e6/16 -> rpm = 30/T, 4-cylinder tach), and the CPU budget
# needs the same clock (the background ROM-check chunk FUN_13808 alone is ~9300 cycles, which must fit between ticks). So the CPU and
# the timers both run at ~63 MHz: TPC = 1 timer count per CPU cycle, CPU_HZ = 63e6, 1 ms = MS = 63000 cycles.
# (Earlier harness assumed 1 ms = 15750 cycles: every real-time quantity was 4x off; firmware-internal timing was already right.)
TPC = 1.0
CPU_HZ = 63.0e6
MS = int(CPU_HZ / 1000)
IC = lambda n: emu.IC_LO + 2 * n
VEC2STUB = {10: 0x263A4, 14: 0x26470, 73: 0x26B00, 76: 0x26BCC, 49: 0x26968, 51: 0x26A34, 94: 0x26608, 95: 0x2653C,
            97: 0x2688C, 98: 0x267B0, 99: 0x266D4}
class Periodic:
    """timer `ctl` (run b7, compare word at ccr) raises IC n every (compare+1) cycles; extra ICs flagged along (ADC0 with ADC1)"""
    def __init__(self, name, n, ctl, ccr, also=(), cnt=None):
        self.name, self.n, self.ctl, self.ccr, self.also, self.cnt = name, n, ctl, ccr, also, cnt; self.next = None; self.count = 0
    def counter(self, c):
        """live timer count consistent with the interrupt schedule (count = period - cycles to the next compare match)"""
        if self.next is None: return 0
        p = self.period(c._regs); return int(((p - (self.next - c.s.cycles)) % p) * TPC)
    def period(self, regs): return max(1, int(round(((regs.get(self.ccr, 0) | regs.get(self.ccr + 1, 0) << 8) + 1) / TPC)))   # in CPU cycles
COUNTERS = {}
SOURCES = [Periodic('tick', 73, 0x3FFF720, 0x3FFF72C, cnt=0x3FFF730),
           Periodic('adc', 14, 0x3FFF6C0, 0x3FFF6CC, also=(13,))]       # ADC1 end; handler waits on ADC0 IF (IC n=13)
RECHECK = int(__import__('os').environ.get('IRQ_RECHECK', '20'))   # 12-04: 1 = deliver at the first instruction boundary after a di section (hardware-like); default 20 unchanged
def run(c, cycles, sources=SOURCES, log=None):
    """run `cycles` emulator cycles with interrupt delivery; returns core status of the last run chunk"""
    end = c.s.cycles + cycles; regs = c._regs
    while c.s.cycles < end:
        nxt = end
        for s in sources:
            if regs.get(s.ctl, 0) & 0x80 and not regs.get(IC(s.n), 0x47) & 0x40:    # running AND unmasked (power-up clock self-tests
                if s.next is None: s.next = c.s.cycles + s.period(regs)           # poll these flags masked; emu.TMR stand-ins serve them)
                nxt = min(nxt, s.next)
            else: s.next = None
        if getattr(c, '_uart2', None): c._uart2.poll(); nxt = min(nxt, c.s.cycles + 2000)
        if getattr(c, '_subcpu', None): c._subcpu.poll(); nxt = min(nxt, c.s.cycles + 2000)
        if getattr(c, '_steer', None): c._steer.step(); nxt = min(nxt, c.s.cycles + 2000)
        if getattr(c, '_engine', None): nxt = min(nxt, max(c.s.cycles + 1, c._engine.poll()))
        if any((regs.get(IC(n), 0x47) & 0xC0) == 0x80 for n in VEC2STUB): nxt = min(nxt, c.s.cycles + RECHECK)   # pending: re-check soon
        c.set_cycle_limit(nxt); st = c.run(1 << 40)
        if st not in (0, 2, 12): return st
        for s in sources:
            if s.next is not None and c.s.cycles >= s.next:
                for k in (s.n,) + s.also: regs[IC(k)] = regs.get(IC(k), 0x47) | 0x80
                s.next += s.period(regs); s.count += 1
        isp = getattr(c, '_isp', None)
        if isp is None: isp = c._isp = []
        del isp[c.isr_depth():]                                          # handlers that returned (RETI) leave the in-service stack
        if not (c.psw & 0x20):                                           # PSW.ID clear: deliver the best pending source
            best = None
            for n in VEC2STUB:
                v = regs.get(IC(n), 0x47)
                if v & 0x80 and not v & 0x40:
                    key = (v & 7, n)                                     # priority level (xxIC PR, 0 = highest), then default order n
                    if best is None or key < best[0]: best = (key, n, v)
            if best and (not isp or best[0][0] < isp[-1]):               # V850: only a strictly higher level preempts a running handler
                (pr, n), v = best[0], best[2]
                regs[IC(n)] = v & ~0x80; c.irq(0x80 + 0x10 * n, VEC2STUB[n]); isp.append(pr)
                if log is not None: log.append((c.s.cycles, n))
    c.set_cycle_limit(0); return 12

for _s in SOURCES:
    if _s.cnt: COUNTERS[_s.cnt] = _s
