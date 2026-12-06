"""ctypes wrapper for the V850E2S C core (v850_core.c -> libv850.dylib)."""
import ctypes as C, os, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
EXT = ".dylib" if sys.platform == "darwin" else ".so"
LIB = os.path.join(HERE, "libv850" + EXT)
SRC = os.path.join(HERE, "v850_core.c")
if not os.path.exists(LIB) or os.path.getmtime(LIB) < os.path.getmtime(SRC):
    for _flags in (["-mcpu=native"], ["-march=native"], []):      # first one the compiler accepts
        try:
            subprocess.check_call([os.environ.get("CC", "cc"), "-O3"] + _flags + ["-Wall", "-shared", "-fPIC", "-o", LIB, SRC],
                                  stderr=subprocess.DEVNULL); break
        except subprocess.CalledProcessError: continue
    else: raise SystemExit("could not compile v850_core.c (need a C compiler: cc/gcc/clang)")
_l = C.CDLL(LIB)

STATUS = {0: "ok", 1: "stop_pc", 2: "maxsteps", 3: "unmapped", 4: "romwrite", 5: "illegal", 6: "div0", 7: "halt",
          8: "hoststop", 9: "trap", 10: "unimpl", 11: "irq", 12: "cycles", 13: "watch", 14: "eiret"}
SR = dict(EIPC=0, EIPSW=1, FEPC=2, FEPSW=3, ECR=4, PSW=5, SCCFG=11, SCBP=12, EIIC=13, FEIC=14, DBIC=15, CTPC=16,
          CTPSW=17, DBPC=18, DBPSW=19, CTBP=20, DIR=21, EIWR=28, FEWR=29, DBWR=30, BSEL=31)


class State(C.Structure):
    _fields_ = [("r", C.c_uint32 * 32), ("pc", C.c_uint32), ("sr", C.c_uint32 * 32),
                ("cycles", C.c_uint64), ("steps", C.c_uint64), ("status", C.c_uint32), ("fault_addr", C.c_uint32),
                ("fault_pc", C.c_uint32), ("last_op", C.c_uint32), ("last_op2", C.c_uint32),
                ("strict", C.c_uint32), ("sysreg_bank_writes", C.c_uint32), ("msg", C.c_char * 160),
                ("eiret_n", C.c_uint32)]


CB = C.CFUNCTYPE(C.c_uint32, C.c_void_p, C.c_uint32, C.c_int, C.c_int, C.c_uint32, C.POINTER(C.c_int))
_l.v850_new.restype = C.c_void_p
_l.v850_state.restype = C.POINTER(State); _l.v850_state.argtypes = [C.c_void_p]
for fn, args, res in [("v850_free", [C.c_void_p], None), ("v850_sizeof_state", [], C.c_size_t),
                      ("v850_add_region", [C.c_void_p, C.c_uint32, C.c_uint32, C.c_void_p, C.c_int], C.c_int),
                      ("v850_set_cb", [C.c_void_p, CB, C.c_void_p], None),
                      ("v850_add_mmio", [C.c_void_p, C.c_uint32, C.c_uint32, C.c_void_p, C.c_void_p], C.c_int),
                      ("v850_set_dma", [C.c_void_p, C.c_uint32, C.c_uint32], None),
                      ("v850_set_slow", [C.c_void_p, C.c_uint32], None), ("v850_set_xbanks", [C.c_void_p, C.c_int], None), ("v850_eh", [C.c_void_p, C.c_int], C.c_uint32), ("v850_sp_track", [C.c_void_p, C.c_int], None),
                      ("v850_sp_min", [C.c_void_p], C.c_uint32), ("v850_samp_n", [C.c_void_p], C.c_uint32),
                      ("v850_sampler", [C.c_void_p, C.c_uint64, C.POINTER(C.c_uint32), C.c_uint32], None),
                      ("v850_isr_depth", [C.c_void_p], C.c_int),
                      ("v850_ci_enable", [C.c_void_p, C.c_uint32, C.c_int, C.c_int, C.c_int], C.c_int),
                      ("v850_ci_ic", [C.c_void_p, C.c_int], C.c_uint32), ("v850_ci_ic_set", [C.c_void_p, C.c_int, C.c_uint32], None),
                      ("v850_ci_raise", [C.c_void_p, C.c_int], None),
                      ("v850_ci_taub_start", [C.c_void_p, C.c_int, C.c_uint64], None), ("v850_ci_taub_stop", [C.c_void_p, C.c_int], None),
                      ("v850_ci_tauj_start", [C.c_void_p, C.c_int, C.c_uint64], None), ("v850_ci_tauj_stop", [C.c_void_p, C.c_int], None),
                      ("v850_ci_tauj_pend", [C.c_void_p, C.c_int, C.c_uint64], None),
                      ("v850_ci_tim", [C.c_void_p, C.c_int, C.c_int, C.c_uint64, C.c_int], None),
                      ("v850_ci_state", [C.c_void_p, C.POINTER(C.c_uint64)], None),
                      ("v850_ci_stats", [C.c_void_p, C.POINTER(C.c_uint64)], None), ("v850_ci_stats_clear", [C.c_void_p, C.c_int], None),
                      ("v850_dma_transfer", [C.c_void_p, C.c_int], None), ("v850_dma_count", [C.c_void_p, C.c_int], C.c_uint32),
                      ("v850_set_stops", [C.c_void_p, C.POINTER(C.c_uint32), C.c_int], None),
                      ("v850_set_zc", [C.c_void_p, C.POINTER(C.c_uint32), C.c_int], None),
                      ("v850_read", [C.c_void_p, C.c_uint32, C.c_int], C.c_uint32),
                      ("v850_write", [C.c_void_p, C.c_uint32, C.c_int, C.c_uint32], None),
                      ("v850_irq", [C.c_void_p, C.c_uint32, C.c_uint32], None), ("v850_irq_clear", [C.c_void_p], None),
                      ("v850_set_irq_stop", [C.c_void_p, C.c_int], None),
                      ("v850_set_cycle_limit", [C.c_void_p, C.c_uint64], None),
                      ("v850_set_wwatch", [C.c_void_p, C.c_uint32, C.c_uint32, C.c_int], None),
                      ("v850_set_rwatch", [C.c_void_p, C.c_uint32, C.c_uint32, C.c_int], None),
                      ("v850_rwatch_keys", [C.c_void_p], C.POINTER(C.c_uint32)), ("v850_rwatch_cnt", [C.c_void_p], C.POINTER(C.c_uint32)),
                      ("v850_rwatch_total", [C.c_void_p], C.c_uint64),
                      ("v850_wwatch_info", [C.c_void_p, C.POINTER(C.c_uint32)], None),
                      ("v850_wlog", [C.c_void_p, C.c_int], None), ("v850_wlog_n", [C.c_void_p], C.c_int),
                      ("v850_wlog_ptr", [C.c_void_p], C.POINTER(C.c_uint32)),
                      ("v850_step", [C.c_void_p], C.c_uint32), ("v850_run", [C.c_void_p, C.c_uint64], C.c_uint32)]:
    f = getattr(_l, fn); f.argtypes = args; f.restype = res
assert _l.v850_sizeof_state() == C.sizeof(State), "State layout mismatch"


class CPU:
    def __init__(self, strict=True):
        self._p = _l.v850_new(); self.s = _l.v850_state(self._p).contents; self._bufs = []; self._cb = None
        self.s.strict = int(strict)

    def __del__(self):
        try: _l.v850_free(self._p)
        except Exception: pass

    def add_region(self, base, data, readonly=False, size=None):
        size = size or len(data)
        buf = (C.c_uint8 * size).from_buffer_copy(bytes(data).ljust(size, b"\0")); self._bufs.append(buf)
        _l.v850_add_region(self._p, base, size, buf, int(readonly)); return buf

    def add_mmio(self, base, size):
        """register window served in C: buffer + per-byte trap map (1 read, 2 write -> periph callback)"""
        buf = (C.c_uint8 * size)(); trap = (C.c_uint8 * size)(); self._bufs += [buf, trap]
        assert _l.v850_add_mmio(self._p, base, size, buf, trap) > 0
        return buf, trap

    # ---- stress knobs (off by default)
    def set_slow(self, frac):
        """CPU slowdown: every instruction costs (1 + frac) x its cycles; timers keep the real clock"""
        _l.v850_set_slow(self._p, int(round(frac * 1024)))
    def sp_track(self, on=True): _l.v850_sp_track(self._p, int(on))
    def set_xbanks(self, on=True):
        """opt-in: storage for system-register banks other than 0/0x10/0x11 (V850E2M Px4 images). Off keeps old behaviour."""
        _l.v850_set_xbanks(self._p, int(on))
    def eh(self):
        """(EH_BASE, EH_CFG, SW_BASE, SW_CFG) exception-handler switching state"""
        return tuple(_l.v850_eh(self._p, i) for i in range(4))
    def sp_min(self): return _l.v850_sp_min(self._p)
    def sampler(self, period, cap=4_000_000):
        self._samp = (C.c_uint32 * (2 * cap))(); _l.v850_sampler(self._p, period, self._samp, cap)
    def samples(self):
        n = _l.v850_samp_n(self._p); return [(self._samp[2 * i], self._samp[2 * i + 1]) for i in range(n)]
    def isr_depth(self): return _l.v850_isr_depth(self._p)

    # ---- INTC + timer engine in C
    def ci_enable(self, cmor0, taub_irq0, tauj_irq0, half): assert _l.v850_ci_enable(self._p, cmor0, taub_irq0, tauj_irq0, int(half)) == 0
    def ci_ic(self, ch): return _l.v850_ci_ic(self._p, ch)
    def ci_ic_set(self, ch, v): _l.v850_ci_ic_set(self._p, ch, v)
    def ci_raise(self, ch): _l.v850_ci_raise(self._p, ch)
    def ci_taub_start(self, m, period): _l.v850_ci_taub_start(self._p, m, period)
    def ci_taub_stop(self, m): _l.v850_ci_taub_stop(self._p, m)
    def ci_tauj_start(self, m, period): _l.v850_ci_tauj_start(self._p, m, period)
    def ci_tauj_stop(self, m): _l.v850_ci_tauj_stop(self._p, m)
    def ci_tauj_pend(self, m, period): _l.v850_ci_tauj_pend(self._p, m, period)
    def ci_tim(self, i, on, cmp, irq): _l.v850_ci_tim(self._p, i, int(on), cmp, irq)
    def ci_state(self):
        o = (C.c_uint64 * 66)(); _l.v850_ci_state(self._p, o)
        return ([(o[3 * m], o[3 * m + 1], o[3 * m + 2]) for m in range(16)], [(o[48 + 3 * m], o[49 + 3 * m], o[50 + 3 * m]) for m in range(4)],
                [(o[60 + 3 * i], o[61 + 3 * i], o[62 + 3 * i]) for i in range(2)])
    def ci_stats(self):
        o = (C.c_uint64 * (7 * 256))(); _l.v850_ci_stats(self._p, o); return [tuple(o[7 * ch:7 * ch + 7]) for ch in range(256)]
    def ci_stats_clear(self, counts=False): _l.v850_ci_stats_clear(self._p, int(counts))

    def set_dma(self, base, stride): _l.v850_set_dma(self._p, base, stride)
    def dma_transfer(self, ch): _l.v850_dma_transfer(self._p, ch)
    def dma_count(self, ch): return _l.v850_dma_count(self._p, ch)

    def set_periph(self, fn):
        """fn(addr, size, is_write, value) -> value or None (None = not claimed -> strict fault)."""
        def _cb(user, a, n, w, v, ok):
            r = fn(a, n, w, v)
            if r is None: ok[0] = 0; return 0
            ok[0] = 1; return r & 0xFFFFFFFF
        self._cb = CB(_cb); _l.v850_set_cb(self._p, self._cb, None)

    def set_stops(self, pcs):
        arr = (C.c_uint32 * len(pcs))(*pcs); self._stops = arr; _l.v850_set_stops(self._p, arr, len(pcs))

    def set_zero_cycle(self, spans):
        """opt-in: instructions at PCs in any [lo, hi) span add no cycles (patched-image vs parent cycle-exact proofs)"""
        flat = [x for lo, hi in spans for x in (lo, hi)]
        arr = (C.c_uint32 * max(1, len(flat)))(*flat); self._zc = arr; _l.v850_set_zc(self._p, arr, len(spans))

    def read(self, a, n): return _l.v850_read(self._p, a, n)
    def write(self, a, n, v): _l.v850_write(self._p, a, n, v & 0xFFFFFFFF)
    def step(self): return _l.v850_step(self._p)
    def run(self, n): return _l.v850_run(self._p, n)
    def irq(self, code, addr): _l.v850_irq(self._p, code, addr)
    def irq_clear(self): _l.v850_irq_clear(self._p)
    def set_irq_stop(self, on): _l.v850_set_irq_stop(self._p, int(on))
    def set_cycle_limit(self, n): _l.v850_set_cycle_limit(self._p, n)
    def set_wwatch(self, lo, hi, on=True): _l.v850_set_wwatch(self._p, lo, hi, int(on))
    def set_rwatch(self, lo, hi, on=True): _l.v850_set_rwatch(self._p, lo, hi, int(on))
    def rwatch(self):
        """read watch result: ({(pc, addr): count}, total reads in range)"""
        k = _l.v850_rwatch_keys(self._p); n = _l.v850_rwatch_cnt(self._p)
        return {(k[2 * i], k[2 * i + 1]): n[i] for i in range(65536) if n[i]}, _l.v850_rwatch_total(self._p)
    def wwatch_info(self):
        o = (C.c_uint32 * 3)(); _l.v850_wwatch_info(self._p, o); return tuple(o)
    def wlog(self, on=True): _l.v850_wlog(self._p, int(on))
    def wlog_entries(self):
        n = _l.v850_wlog_n(self._p); p = _l.v850_wlog_ptr(self._p)
        return [(p[3 * i], p[3 * i + 1], p[3 * i + 2]) for i in range(n)]
    @property
    def psw(self): return self.s.sr[5]
    def status_str(self): return STATUS.get(self.s.status, str(self.s.status)) + (" " + self.s.msg.decode() if self.s.msg else "")
