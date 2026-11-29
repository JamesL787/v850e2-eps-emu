"""Replay to assist, then watch RAM writes (first N distinct writer PCs) for the given gp offsets.
  python3 probe.py SEG.pkl SECONDS gpoff[:len] ...
"""
import _env, paths  # noqa: F401  (sys.path + data/out locations)
import sys, os, pickle
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(os.path.dirname(HERE), "v850emu"))
import boot

GP = boot.GP


class Replay:
    def __init__(self, pkl, which="pilot", start=0.0):
        self.fr = pickle.load(open(pkl, "rb")); self.which = which
        self.c, self.p, self.ram = boot.make(which); self.hooks = boot.seed_hooks(which); boot.sensor_standins(self.p, which)
        boot.run(self.c, 1 << 40, p=self.p, hooks=self.hooks, until=boot.BOOT_CYCLES)
        rx = {(b["id"] >> 18) & 0x7FF for b in self.p.fcn0.mb if (b["strb"] >> 3) & 0xF and not b["id"] & 0x80000000}
        ins = sorted((t, a, d) for t, b, a, d in self.fr if (b == 0 and a in rx and a != 0xE4) or (b == 128 and a == 0xE4))
        self.ins = [x for x in ins if x[0] >= ins[0][0] + start]
        self.t0 = self.ins[0][0]; self.c0 = self.c.s.cycles; self.i = 0; self.core_stop = None
        self.exact_hooks = False                 # opt-in: see boot.run

    def torque_input(self):
        """drive the torque sensor (ADC ch14 main, ch12 mirrored sub) from the logged 0x18F torque field:
        T = 3500/1024 * (ch14 - 32768) * 3/16 (FUN_36CD6 <- 4A9A <- 4ABE <- 4498 <- 7AD8 <- avg4(ch14)); car sum ch12+ch14
        = 65584 kept. NOTE: makes the 0x18F torque field circular - compare other outputs."""
        tq = [(t, int.from_bytes(d[0:2], "big", signed=True)) for t, b, a, d in self.fr if b == 0 and a == 0x18F]
        self._tq = tq; self._tqi = 0
        def on_ms(r):
            tl = r.tlog()
            while r._tqi + 1 < len(r._tq) and r._tq[r._tqi + 1][0] <= tl: r._tqi += 1
            T = r._tq[r._tqi][1]
            if os.environ.get("M4_TQINTERP") == "1" and r._tqi + 1 < len(r._tq):   # linear interpolation instead of hold
                (ta, Ta), (tb, Tb) = r._tq[r._tqi], r._tq[r._tqi + 1]
                if tb > ta: T = Ta + (Tb - Ta) * min(1.0, max(0.0, (tl - ta) / (tb - ta)))
            ch14 = max(0, min(0xFFF0, int(32768 + T * 16 * 1024 / (3 * 3500)))) & 0xFFF0
            r.p.adc_dyn[14] = ch14; r.p.adc_dyn[12] = (65584 - ch14) & 0xFFF0
        return on_ms

    def tlog(self): return self.t0 + (self.c.s.cycles - self.c0) / 80e6

    def advance(self, secs, on_ms=None):
        end = self.c.s.cycles + int(secs * 80e6)
        while self.c.s.cycles < end:
            tgt = self.c.s.cycles + 80000
            while self.c.s.cycles < tgt:
                st, _, _ = boot.run(self.c, 1 << 40, p=self.p, hooks=self.hooks, until=tgt, exact_hooks=self.exact_hooks)
                if st == 13: return 13
                if st not in (2, 12): self.core_stop = (st, self.c.s.pc, self.c.status_str()); return st   # core fault
            tl = self.tlog()
            while self.i < len(self.ins) and self.ins[self.i][0] <= tl:
                self.p.fcn0.inject(self.ins[self.i][1], self.ins[self.i][2]); self.i += 1
            if on_ms: on_ms(self)
        return 0


if __name__ == "__main__":
    r = Replay(sys.argv[1]); r.advance(float(sys.argv[2]))
    c = r.c
    for spec in sys.argv[3:]:
        o, n = (spec.split(":") + ["2"])[:2]; a = GP - int(o, 16); n = int(n)
        c.set_wwatch(a, a + n, True); pcs = {}
        for _ in range(40):
            if r.advance(0.01) != 13: continue
            pc, ad, v = c.wwatch_info(); pcs.setdefault(pc, v)
            if len(pcs) >= 4: break
        c.set_wwatch(0, 0, False)
        print("gp-%s writers:" % o, {hex(k): hex(v) for k, v in pcs.items()})
