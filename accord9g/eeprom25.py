"""25xx SPI EEPROM on the 39980 board's CSIB (CB0) port, as the T2F driver uses it (FUN_218dc WRITE 02, FUN_2194c READ 03,
21a30 RDSR 05, 21ac0 WREN 06, 21a90 WRDI 04; 16-bit address). Registers (26-bit addresses):
 0x3FFF404 bit2 = chip select (0 = selected), 0x3FFF910 CB0CTL0 (b7 PWR, b6 TXE, b5 RXE, b0 SCE), 0x3FFF913 CB0STR (b7 busy:
 always 0 here), 0x3FFF914 CB0RX, 0x3FFF916 CB0TX. Reception: a read of CB0RX with PWR+RXE+SCE returns the previous byte and
 clocks the next one (driver does a dummy read first, clears SCE before the last read) - matches both READ and RDSR."""
class EEPROM25:
    def __init__(self, size=0x10000, fill=0xFF, data=None):
        self.mem = bytearray(data) if data is not None else bytearray([fill]) * size
        self.size = len(self.mem); self.wel = 0; self.cs = False; self.buf = []; self.out = None
        self.log = []                                    # (op, addr, n) per transaction
    def select(self, on):
        if on and not self.cs: self.buf = []; self.out = None; self.addr = None
        if not on and self.cs: self._end()
        self.cs = on
    def _end(self):
        b = self.buf
        if not b: return
        cmd = b[0]
        if cmd == 0x06: self.wel = 1
        elif cmd == 0x04: self.wel = 0
        elif cmd == 0x02 and len(b) >= 3:
            a = (b[1] << 8 | b[2]) % self.size; data = b[3:]
            self.log.append(('W', a, len(data), self.wel))
            if self.wel:
                for i, v in enumerate(data): self.mem[(a + i) % self.size] = v
            self.wel = 0
        elif cmd == 0x03 and len(b) >= 3: self.log.append(('R', (b[1] << 8 | b[2]) % self.size, self._nread))
    def shift_in(self, v):
        if not self.cs: return
        self.buf.append(v & 0xFF)
        if len(self.buf) == 3 and self.buf[0] == 0x03: self.addr = (self.buf[1] << 8 | self.buf[2]) % self.size; self._nread = 0
    def clock_out(self):
        if not self.cs or not self.buf: return 0xFF
        cmd = self.buf[0]
        if cmd == 0x05: return self.wel << 1             # WIP=0 always
        if cmd == 0x03 and self.addr is not None:
            v = self.mem[self.addr]; self.addr = (self.addr + 1) % self.size; self._nread += 1; return v
        return 0xFF
class CSIB_EEPROM:
    CS, CTL0, STR, RX, TX = 0x3FFF404, 0x3FFF910, 0x3FFF913, 0x3FFF914, 0x3FFF916
    def __init__(self, eeprom, regs):
        self.e = eeprom; self.regs = regs; self.rx = 0xFF
    def access(self, a, n, w, v):
        """returns value for reads, True for handled writes, None if not ours"""
        if a == self.CS:
            if w: self.regs[a] = v & 0xFF; self.e.select(not (v & 4)); return True
            return None
        if a == self.STR: return 0 if not w else True
        if a == self.TX and w:
            c = self.regs.get(self.CTL0, 0)
            if (c & 0xC0) == 0xC0: self.e.shift_in(v)
            return True
        if a == self.RX and not w and n == 1:
            r = self.rx; c = self.regs.get(self.CTL0, 0)
            if (c & 0xA1) == 0xA1: self.rx = self.e.clock_out()
            return r
        return None
