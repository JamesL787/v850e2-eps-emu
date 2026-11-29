"""FCN CAN controller model (V850E2/Fx4-G hardware manual R01UH0366EJ0100 chapter 18; same module on this Fx4 part).

Register map relative to the unit base (FCN0 0xFF480000, FCN1 0xFF4A0000), FACT from the manual tables 18-13..18-18:
  global   0x0008 GMCSPRE (8)   0x8000 GMCLCTL (16, set/clear)   0x8018 GMABCTL (16, set/clear)   0x0020 GMADCTL (8)
  channel  0x0248 CMLCSTR  0x024C CMINSTR  0x0268 CMBRPRS  0x0278 CMLISTR  0x0288 CMLOSTR (8)
           0x8240 CMCLCTL  0x8250 CMERCNT  0x8258 CMIECTL  0x8260 CMISCTL  0x8270 CMBTCTL  0x8280 CMRGRX  0x8290 CMTGTX
           0x8298 CMTSCTL (16; CLCTL/IECTL/ISCTL/RGRX/TGTX/TSCTL are set/clear)   masks 0x8300.. / 0x10300..
  buffer m (stride 0x40): data byte k at 0x1000+4k, half j at 0x9000+8j, words at 0x11000/0x11010;
           0x1020 DTLGB, 0x1024 STRB, 0x9028/0x9030 MID0H/MID1H, 0x11028 MID0W (bit31 IDE, std id in 28:18),
           0x9038 CTL (set/clear: bit0 RDY, 1 TRQ, 2 DTN, 3 IE, 4 MOW, 6 NH; read bit9 TCP, bit13 MUC)
Set/clear (18.6): a 16-bit write clears the bits set in the low byte, then sets the bits set in the high byte.

Behaviour (INFERENCE where the manual describes it only in prose):
  * modes change at once (CMCLCTL read MDOF = last OP written), GMCLCTL read bit0 PWOM = GOM, bit15 MBON-like = GOM;
  * TX: setting TRQ on a ready transmit buffer (STRB SSMT == 0) captures the frame at once, clears TRQ, sets ISCTL bit0
    and pushes m to the transmit history list (TGTX);
  * RX: inject(id, data, ext) stores into the first ready receive buffer (SSMT 1..5) whose ID matches (mask registers
    with 1 = don't care, as in AFCAN), sets DTN (MOW if DTN was set), ISCTL bit1 and the receive history list (RGRX);
  * no bit timing, error counters, arbitration or bus-off; interrupts are not wired (the app does not unmask any CAN
    INTC channel during init).
"""
import collections


class FCN:
    NMB = 64

    def __init__(self, periph, base, name="FCN0"):
        self.p, self.base, self.name = periph, base, name
        self.r = collections.defaultdict(int)          # global/channel regs by offset
        self.mb = [{"d": bytearray(8), "dlc": 0, "strb": 0, "id": 0, "ctl": 0} for _ in range(self.NMB)]
        self.tx_log = []                               # (cycle, id, ext, bytes)
        self.rx_hist = collections.deque(); self.tx_hist = collections.deque()
        self.rx_count = self.rx_drop = 0
        periph.handlers.insert(0, (base, base + 0x20000, self.access))

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _sc(cur, v):
        return (cur & ~(v & 0xFF)) | ((v >> 8) & 0xFF)

    def access(self, a, n, w, v):
        off = a - self.base
        # message buffers
        for lo, kind in ((0x1000, "b"), (0x9000, "h"), (0x11000, "w")):
            if lo <= off < lo + 0x40 * self.NMB:
                m, o = divmod(off - lo, 0x40)
                return self._mb(self.mb[m], m, kind, o, n, w, v)
        if w: self._wr(off, n, v); return 0
        return self._rd(off, n)

    def _mb(self, b, m, kind, o, n, w, v):
        if kind == "b":
            if o < 0x20 and o % 4 == 0:
                k = o // 4
                if w: b["d"][k] = v & 0xFF; return 0
                return b["d"][k]
            if o == 0x20:
                if w: b["dlc"] = v & 0xF; return 0
                return b["dlc"]
            if o == 0x24:
                if w: b["strb"] = v & 0xFF; return 0
                return b["strb"]
        elif kind == "h":
            if o < 0x20 and o % 8 == 0:
                j = o // 8
                if w: b["d"][2 * j] = v & 0xFF; b["d"][2 * j + 1] = (v >> 8) & 0xFF; return 0
                return b["d"][2 * j] | b["d"][2 * j + 1] << 8
            if o in (0x28, 0x30):
                sh = 0 if o == 0x28 else 16
                if w: b["id"] = (b["id"] & ~(0xFFFF << sh)) | ((v & 0xFFFF) << sh); return 0
                return (b["id"] >> sh) & 0xFFFF
            if o == 0x38:
                if not w: return b["ctl"]
                old = b["ctl"]; b["ctl"] = self._sc(old, v) & 0xFF | (old & 0xFF00)
                if (b["ctl"] & 2) and not (old & 2): self._tx(m, b)
                return 0
        else:
            if o in (0x00, 0x10):
                k = 0 if o == 0 else 4
                if w:
                    for i in range(min(n, 4)): b["d"][k + i] = (v >> (8 * i)) & 0xFF
                    return 0
                return int.from_bytes(bytes(b["d"][k:k + 4]), "little")
            if o == 0x28:
                if w: b["id"] = v & 0xFFFFFFFF; return 0
                return b["id"]
        return 0

    SC = (0x8000, 0x8018, 0x8240, 0x8258, 0x8280, 0x8290, 0x8298)

    def _wr(self, off, n, v):
        if off == 0x8000:                                         # GMCLCTL: GOM 1 -> 0 = global reset of the unit
            old = self.r[off]; self.r[off] = self._sc(old, v)
            if (old & 1) and not (self.r[off] & 1): self.unit_reset()
            return
        if off in self.SC: self.r[off] = self._sc(self.r[off], v)
        elif off == 0x8260: self.r[off] &= ~(v & 0xFF)          # ISCTL: write 1 clears
        else:
            for i in range(n): self.r[off + i] = (v >> (8 * i)) & 0xFF if n > 1 else v & 0xFF
            if n > 1: self.r[off] = v & ((1 << (8 * n)) - 1)

    def _rd(self, off, n):
        if off == 0x8000:                                         # GMCLCTL
            gom = self.r[off] & 1; return gom | (self.r[off] & 0x02) | (0x8000 if gom else 0)
        if off == 0x8240:                                         # CMCLCTL: MDOF = OP, no tx/rx in progress
            c = self.r[off]; return (c & 0x07) | (c & 0x18)
        if off == 0x8258: return self.r[off] & 0x7F
        if off == 0x8260: return self.r[off] & 0x7F
        if off in (0x8280, 0x8290):                               # history: read returns entry and advances (18.x RHL/THL)
            q = self.rx_hist if off == 0x8280 else self.tx_hist
            if not q: return 0x0002
            return q.popleft() << 8
        if off == 0x024C: return 0                                # CMINSTR: error active, no bus-off
        if off == 0x0278: return self.rx_hist[-1] if self.rx_hist else 0
        if off == 0x0288: return self.tx_hist[-1] if self.tx_hist else 0
        if off in (0x8250,): return 0
        return self.r[off] & ((1 << (8 * n)) - 1)

    def unit_reset(self):
        """GOM cleared (boot 0xA26C / loader re-init before reprogramming): INFERENCE from the AFCAN/FCN global-mode
        description - the receive/transmit history lists and interrupt status return to reset values (buffer
        control is left as written: clearing it changed the golden fingerprints, NOT verified which is right).
        Without it, receive-history entries of the app's buffers survived into the boot loader (2026-11-24)."""
        if getattr(self, "full_reset", False):                   # opt-in (flash_emu.py): buffers unconfigured too
            for b in self.mb: b["ctl"] = 0; b["strb"] = 0
        self.rx_hist.clear(); self.tx_hist.clear(); self.r[0x8260] = 0; self.resets = getattr(self, "resets", 0) + 1

    def history_pop(self, rx=True):
        q = self.rx_hist if rx else self.tx_hist
        if q: q.popleft()

    # ------------------------------------------------------------------ frames
    @staticmethod
    def _decode_id(raw):
        ext = bool(raw & 0x80000000)
        return (raw & 0x1FFFFFFF, True) if ext else ((raw >> 18) & 0x7FF, False)

    def operational(self):
        return (self.r[0x8000] & 1) and (self.r[0x8240] & 7) in (1, 2, 3)

    def _tx(self, m, b):
        if (b["strb"] >> 3) & 0xF: return                         # not a transmit buffer
        cid, ext = self._decode_id(b["id"])
        self.tx_log.append((self.p.c.s.cycles, cid, ext, bytes(b["d"][:b["dlc"]]), m))
        b["ctl"] &= ~2; b["ctl"] |= 0x200
        self.r[0x8260] |= 1
        if not b["ctl"] & 0x40: self.tx_hist.append(m)
        if len(self.tx_hist) > 23: self.tx_hist.popleft()

    def _mask(self, k):
        return self.r[0x10300 + 0x10 * (k - 1)] if k else 0

    def inject(self, cid, data, ext=False):
        raw = (cid & 0x1FFFFFFF) | 0x80000000 if ext else (cid & 0x7FF) << 18
        order = list(enumerate(self.mb))
        if getattr(self, "prefer_empty", False):          # opt-in (flash_emu.py): a matching buffer with DTN clear first,
            order.sort(key=lambda mb: bool(mb[1]["ctl"] & 4))   # overwrite only when all are full (INFERENCE, AFCAN rule)
        for m, b in order:
            ssmt = (b["strb"] >> 3) & 0xF
            if not (b["ctl"] & 1) or ssmt == 0 or ssmt > 5: continue
            if bool(b["id"] & 0x80000000) != ext: continue
            care = ~self._mask(ssmt - 1) if ssmt > 1 else 0xFFFFFFFF
            care &= 0x1FFFFFFF if ext else (0x7FF << 18)
            if (b["id"] ^ raw) & care: continue
            if b["ctl"] & 4: b["ctl"] |= 0x10; self.overwrites = getattr(self, "overwrites", 0) + 1   # overwrite
            b["d"][:] = bytes(data[:8]).ljust(8, b"\0"); b["dlc"] = len(data)
            b["id"] = (b["id"] & 0x80000000) | (raw & 0x1FFFFFFF) if ext else (b["id"] & ~(0x7FF << 18)) | raw
            b["ctl"] |= 4; self.r[0x8260] |= 2
            if not b["ctl"] & 0x40: self.rx_hist.append(m)
            self.rx_count += 1
            if len(self.rx_hist) > 23: self.rx_hist.popleft(); self.hist_ovf = getattr(self, 'hist_ovf', 0) + 1
            return m
        self.rx_drop += 1
        return None
