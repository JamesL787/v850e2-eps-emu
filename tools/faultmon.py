"""Fault monitor for replays at real timing (the emulator always counts cycles; there is no zero-cycle mode).
Attach to a probe.Replay before advance():  mon = FaultMon(r); r.advance(secs, mon.wrap(on_ms)); print(mon.text())
Watches (firmware paths traced in the Pilot/T6Z V850 app):
  * fault CONFIRM 0x53820(id) and HEAL 0x53C02(id): exact cycle + caller (lp)              [PC hooks]
  * confirmed bitmap gp-0x62FC (set in 0x53820 via 0x541FA), pending bitmap gp-0x630C (0x541A6), fault word gp-0x61DA
    (0x53650 flag 0x10), severe latch gp-0x612A, EPS state gp-0x6138 (4 power-up, 8 init, 0x10 assist, 0x20 fault,
    0x40 off), control run gp-0x4CF4                                                      [1 ms polling]
  * data-flash program / erase commands (DTC / EEPROM persistence; periph fcu_log)         [1 ms polling]
  * CPU exception vectors 0x10-0x70 and the reset vector 0 reached after start             [PC hooks]
  * core stops (illegal / unmapped / trap / div0 / halt ...: probe.Replay.core_stop)
  * watchdog WDTA0 kicks (0xFF806000 writes): interval min/median/max; gap > WD_GAP_X x median flagged
  * peripheral registers first touched after start outside every modelled range (V850_FASTMMIO window accesses are
    not visible; windows are modelled anyway)
"""
import _env, paths  # noqa: F401  (sys.path + data/out locations)
import os, sys, collections, statistics
GP = 0xFEE03400
EXC = {0x00: "RESET", 0x10: "FENMI", 0x20: "FEINT", 0x30: "SYSERR", 0x40: "TRAP0", 0x50: "TRAP1", 0x60: "RIE", 0x70: "UCPOP/FPU"}
WD_GAP_X = 4.0


class FaultMon:
    def __init__(self, r):
        import boot
        self.r = r; c = r.c; self.ev = []; self.kicks = []
        w = getattr(r, "which", "pilot"); self.gv = lambda o: boot.gv(w, o)          # Pilot offsets -> this image
        def t(): return (c.s.cycles - r.c0) / 80e6
        self.t = t
        r.hooks[boot.ca(w, 0x53820)] = lambda cc: self.ev.append((t(), "CONFIRM", cc.s.r[6] & 0xFF, "lp %x" % cc.s.r[31]))
        r.hooks[boot.ca(w, 0x53C02)] = lambda cc: self.ev.append((t(), "HEAL", cc.s.r[6] & 0xFF, "lp %x" % cc.s.r[31]))
        for v, nm in EXC.items():
            r.hooks[v] = (lambda nm: lambda cc: self.ev.append((t(), "EXCEPTION", nm, "from %x" % cc.s.sr[2 if nm.startswith("FE") else 0])))(nm)
        c.set_stops(list(r.hooks))
        p = r.p
        @p.on(0xFF806000, 0xFF806001)
        def _wdkick(a, n, w, v):
            if w: self.kicks.append(c.s.cycles)
            return None
        self.prev = self.snap(); self.fcu0 = len(getattr(p, "fcu_log", [])); self.first0 = set(p.first)
        self.mod = ([(lo, hi) for lo, hi, fn in p.handlers if fn.__name__ not in ("_wdkick",)] + [(lo, hi) for lo, hi, b, tr in p.windows]
                    + [(0xFF434000, 0xFF435000)])           # FCU registers (periph._fcu_cmd / FSTATR model)

    def snap(self):
        c = self.r.c; g = self.gv
        return {"confirmed": bytes(c.read(g(0x62FC) + i, 1) for i in range(16)), "pending": bytes(c.read(g(0x630C) + i, 1) for i in range(16)),
                "fault_word": c.read(g(0x61DA), 2), "latch": c.read(g(0x612A), 1), "state": c.read(g(0x6138), 1), "run": c.read(g(0x4CF4), 1)}

    @staticmethod
    def bits(b): return {8 * i + k for i, x in enumerate(b) for k in range(8) if x >> k & 1}

    def poll(self):
        s = self.snap(); p = self.prev; t = self.t()
        for k in ("confirmed", "pending"):
            if s[k] != p[k]:
                on, off = self.bits(s[k]) - self.bits(p[k]), self.bits(p[k]) - self.bits(s[k])
                if on: self.ev.append((t, k.upper() + "+", sorted(on), ""))
                if off: self.ev.append((t, k.upper() + "-", sorted(off), ""))
        for k in ("fault_word", "latch", "state", "run"):
            if s[k] != p[k]: self.ev.append((t, k.upper(), "%x -> %x" % (p[k], s[k]), ""))
        log = getattr(self.r.p, "fcu_log", [])
        while self.fcu0 < len(log):
            e = log[self.fcu0]; self.ev.append((t, "DATAFLASH", e[:3], e[3].hex() if len(e) > 3 else "")); self.fcu0 += 1
        self.prev = s

    def wrap(self, on_ms=None):
        def cb(rr):
            if on_ms: on_ms(rr)
            self.poll()
        return cb

    def finish(self):
        self.poll()
        if self.r.core_stop: self.ev.append((self.t(), "CORE_STOP", self.r.core_stop, ""))
        new = [k for k in self.r.p.first if k not in self.first0 and not any(lo <= k[0] < hi for lo, hi in self.mod)]
        self.new_regs = new
        iv = [(b - a) / 80e6 * 1e3 for a, b in zip(self.kicks, self.kicks[1:])]
        self.wd = (len(self.kicks), min(iv), statistics.median(iv), max(iv)) if iv else (len(self.kicks), 0, 0, 0)
        if self.kicks:
            last_gap = (self.r.c.s.cycles - self.kicks[-1]) / 80e6 * 1e3
            if iv and (self.wd[3] > WD_GAP_X * self.wd[2] or last_gap > WD_GAP_X * self.wd[2]):
                self.ev.append((self.t(), "WATCHDOG_GAP", "max %.1f ms, since last %.1f ms, median %.1f ms" % (self.wd[3], last_gap, self.wd[2]), ""))
        elif self.t() > 0.05:
            self.ev.append((self.t(), "WATCHDOG_GAP", "no kicks", ""))
        return self

    BAD = ("CONFIRM", "CONFIRMED+", "EXCEPTION", "CORE_STOP", "WATCHDOG_GAP", "LATCH")
    # DATAFLASH (EEPROM program/erase) is informational: the app rewrites two 32-byte blocks (data flash 0x6C0, 0xB20)
    # right after init on every power-up; DTC storage follows a CONFIRM, which is flagged. ab.py compares the writes.

    def verdict(self):
        bad = [e for e in self.ev if e[1] in self.BAD or (e[1] == "STATE" and e[2].endswith(("-> 20", "-> 40")))]
        return ("CLEAN" if not bad and not self.new_regs else "FAULTS"), bad

    def text(self):
        v, bad = self.verdict()
        L = ["fault monitor: %s  (%d events, %d flagged; watchdog kicks %d, interval min %.2f median %.2f max %.2f ms)" % ((v, len(self.ev), len(bad)) + self.wd)]
        for e in self.ev[:60]: L.append("  t+%7.3f %-12s %s %s%s" % (e[0], e[1], e[2], e[3], "   <-- FLAG" if e in bad else ""))
        if len(self.ev) > 60: L.append("  ... %d more" % (len(self.ev) - 60))
        if self.new_regs: L.append("  unmodelled registers first touched after start: " + " ".join("%x/%d%s" % (a, n, "W" if w else "R") for a, n, w in self.new_regs[:20]))
        return "\n".join(L)


if __name__ == "__main__":
    # python3 faultmon.py SEG START SECS [image|car:app.bin]
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    seg, st, secs = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]); img = sys.argv[4] if len(sys.argv) > 4 else "pilot_port"
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "v850emu")); import boot; img, rwd = boot.image_arg(img)
    if rwd: os.environ["V850_APP"] = rwd
    import run_m4
    r, on_ms = run_m4.setup(paths.data(seg), 54.4, st, img)
    mon = FaultMon(r); r.advance(secs, mon.wrap(on_ms)); print(mon.finish().text())
    sys.exit(0 if mon.verdict()[0] == "CLEAN" else 1)
