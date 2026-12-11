"""aFCAN message buffers on the V850ES/FG2 as the T2F app uses them (FUN_21548): buffer m at 0x3FEE100 + 0x20m:
+0..7 data, +8 DLC, +9 CONF, +0xA IDL (16), +0xC IDH (16), +0xE MCTRL set/clear register (write: low byte clears, high
byte sets; bit0 RDY, bit1 TRQ). A TRQ set is taken as an immediate transmission: frame logged, TRQ cleared.
Standard ID = IDH bits 12..2 (IDE = IDH b15; extended ID = IDH b12..0 << 16 | IDL)."""
BASE, N = 0x3FEE100, 32
class CAN:
    def __init__(self, regs, cpu):
        self.regs, self.c = regs, cpu; self.st = [0] * N; self.tx = []
    def _w16(self, a): return self.regs.get(a, 0) | self.regs.get(a + 1, 0) << 8
    def access(self, a, n, w, v):
        if not (BASE <= a < BASE + 0x20 * N): return None
        m, off = divmod(a - BASE, 0x20)
        if off == 0xE:
            if not w: return self.st[m] if n >= 2 else self.st[m] & 0xFF
            self.st[m] &= ~(v & 0xFF) & 0xFFFF; self.st[m] |= (v >> 8) & 0xFF
            if self.st[m] & 2:
                b = BASE + 0x20 * m; idh, idl = self._w16(b + 0xC), self._w16(b + 0xA)
                cid = ((idh & 0x1FFF) << 16 | idl) if idh & 0x8000 else (idh >> 2) & 0x7FF
                dlc = self.regs.get(b + 8, 0) & 0xF
                self.tx.append((self.c.s.cycles, m, cid, dlc, bytes(self.regs.get(b + i, 0) for i in range(min(dlc, 8)))))
                self.st[m] &= ~2
            return True
        return None
