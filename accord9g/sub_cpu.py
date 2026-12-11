"""STAND-IN sub-microcontroller on UART0 (9-bit, ~9600 baud). FACT (FUN_12EC4 RX, FUN_12F2C unpack, FUN_1317C tables,
FUN_21334 TX, FUN_21350 polled RX via IC 0x3FFF1E2 b7 + UA0RX 0x3FFFA06):
- main -> sub frames start with header 0x110 (table A: config word, learned gains, ...) or 0x190 (table B: offsets, ...).
- sub -> main frames: 32 chars, header 0x120 (accepted while gp+0x58BB = 0) or 0x1A0 (when 0x58BB = 1), 30 data bytes copied in
  pairs to the RX pointer table (byte k -> var[k]), last byte makes the 8-bit sum of all 32 bytes 0. A frame with 0x5AD7 = 0x5AD8
  = 0 resets the comm-timeout counter 0x57B3 (fault 0x17 at FUN_C1D4) and counts 0x57A4.
- RX table hdr 0x20: 1:5ADB 2:5ADA 3:5AD7 4:5AD8 5:5AD5 6:5AD6 7:5AD2 8:5AD3 9:5ACD 10:5ACC 11:57AD 12:57AC 13:57AF 14:57AE
  15:57B1 16:57B0 17:5ACE 18:5AD4 19:57A7 (16-bit values big-endian on the wire: 57AC = battery, 57AE / 57B0 = the sub's
  torque-sensor readings, compared with gp+0x563C/0x563E within 1023 at sequencer step 18 FUN_C098).
- RX table hdr 0xA0: 1:5ADB 2:5ADA 3:5AD7 4:5AD8 5:5AD5 6:5AD6 7:5AD1 8:5AD0 9:57A6 10:57A7.
Model: answers each main header (0x110 -> 0x20 frame, 0x190 -> 0xA0 frame) with: 0x5ADB = 0x83 (b1: step 18 FUN_1E8A0(2), b0: step 19, b7: LKAS permission -> gp+0x6D74, FUN_256DC; must equal main's
engaged state 0x6D73 or FUN_25192 raises fault 0x32 -> stand-in mirrors 0x6D73 one frame late), error flags 0,
battery 0x8000, torque readings mirrored live from the main ADC values; everything else 0. Semantics of most fields: unknown."""
import struct, irq
GP = 0x3FF4000
CHAR = int(11 / 9600 * irq.CPU_HZ)          # 11-bit (9-bit data) character at ~9600 baud
RXD, IC_RX = 0x3FFFA06, 0x3FFF1E2
class SubCPU:
    def __init__(self, c):
        self.c = c; self.q = []; self.next = 0; self.frames = 0; self.tx = []; c._subcpu = self
    def _r16(self, off): return struct.unpack_from('<H', self.c._ram, GP + off - 0x3FF0000)[0]
    def reply(self, hdr):
        d = [0] * 32; d[0] = hdr
        lk = 0x80 if self.c._ram[GP + 0x6D73 - 0x3FF0000] else 0     # mirror main's LKAS-engaged state (FUN_25192: 0x6D73 ^ 0x5ADB b7 -> fault 0x32)
        if hdr == 0x20:
            d[1] = 0x03 | lk
            for k, v in ((11, 0x8000), (13, self._r16(0x563C)), (15, self._r16(0x563E))): d[k] = v >> 8; d[k + 1] = v & 0xFF
        else:
            d[1] = 0x03 | lk
        d[31] = (-sum(d[:31])) & 0xFF
        self.q += [0x100 | d[0]] + d[1:]; self.frames += 1
    def on_tx(self, v):
        self.tx.append(v & 0x1FF)
        if v & 0x100:
            h = v & 0xFF
            if h == 0x10: self.reply(0x20)
            elif h == 0x90: self.reply(0xA0)
    def poll(self):
        c = self.c
        if self.q and c.s.cycles >= self.next and not (c._regs.get(IC_RX, 0x47) & 0x80):
            v = self.q.pop(0); c._regs[RXD] = v & 0xFF; c._regs[RXD + 1] = v >> 8
            c._regs[IC_RX] = c._regs.get(IC_RX, 0x47) | 0x80; self.next = c.s.cycles + CHAR
