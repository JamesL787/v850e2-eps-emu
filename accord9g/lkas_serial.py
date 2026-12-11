"""UART2 = LKAS serial link (9600 baud) between the Sensing side and the T2F EPS (FACT from FUN_23610/23200/2338C; enabled by
config bit 0 -> gp+0x581E -> FUN_1EDB8 init). EPS receive (UA2RX 0x3FFFA26, vector 98): 4-byte frames, byte0 b7 = 0 (sync),
bytes 1-3 b7 = 1. Validator FUN_24A04 (error mask -> gp+0x6D16, nonzero = torque ignored): (b0+b1+b2+b3)&0x7F == 0; b0 b5
toggles every frame; exactly one of (b1 b5, b2 b6); b2 b4-3 in {0,1,2}; b2 b2-0 (state 0x6C0B) in {0,1,2,4}. Supervisor FUN_248E0:
b1 b6 (0x6C0A, LKAS-side OK) must be 1 or fault 0x37 latches 0x6D01 (torque 0). Fields: torque 9-bit signed = (b0 & 0xF) << 5 | (b1 & 0x1F); b0 b6 = request (0x6C0D; torque forced 0
when clear in some states); b1 b6 -> 0x6C0A, b1 b5 -> 0x6C15; b2 b5 -> 0x6C0E, b2 b4-3 -> mode 0x6C09 (0/1/2); b3 = check
= (-(b0+b1+b2)) & 0x7F | 0x80 (satisfies the validator). Decode: torque*16 clamped +/-3840 (0x27072/4), speed table limit,
sign by config bit 19 -> gp+0x6D90. EPS reply (UA2TX 0x3FFFA28, vector 99 per byte): 5 bytes from FUN_2338C."""
import irq
CHAR = int(10 / 9600 * irq.CPU_HZ)               # cycles per 10-bit character at 9600 baud
RXD, TXD = 0x3FFFA26, 0x3FFFA28
_tog = [0]
def frame(torque, request=1, mode=0, state=1, ok=1, b1flags=0, b2flags=0x40):
    """valid LKAS-side frame; b2flags 0x40 / b1flags 0x20 is the complement pair (exactly one); ok = b1 b6.
    ENGAGE (FUN_247F6 -> gp+0x6D70): assist on, b1 b5 = 1 (so b2 b6 = 0), b1 b6 (0x6C0A) = 0, b0 b4 = 0, fault 0x37 not latched,
    torque within 0x270BA..0x270BC; plus sub-CPU permission 0x5ADB b7. Use engaged(torque)."""
    t = torque & 0x1FF; _tog[0] ^= 1
    b0 = (request << 6) | (_tog[0] << 5) | (t >> 5)
    b1 = 0x80 | (ok << 6) | b1flags | (t & 0x1F)
    b2 = 0x80 | b2flags | ((mode & 3) << 3) | (state & 7)
    b3 = ((-(b0 + b1 + b2)) & 0x7F) | 0x80
    return bytes([b0, b1, b2, b3])
class Link:
    def __init__(self, c):
        self.c = c; self.rxq = []; self.next_rx = 0; self.tx = []; self.tx_due = None
        c._uart2 = self
    def send(self, data): self.rxq += list(data)
    def poll(self):
        c, regs = self.c, self.c._regs
        if self.rxq and c.s.cycles >= self.next_rx:
            regs[RXD] = self.rxq.pop(0); regs[irq.IC(98)] = regs.get(irq.IC(98), 0x47) | 0x80; self.next_rx = c.s.cycles + CHAR
        if self.tx_due is not None and c.s.cycles >= self.tx_due:
            regs[irq.IC(99)] = regs.get(irq.IC(99), 0x47) | 0x80; self.tx_due = None
    def on_tx(self, v): self.tx.append((self.c.s.cycles, v & 0xFF)); self.tx_due = self.c.s.cycles + CHAR

def engaged(torque, **kw):
    """frame that requests LKAS engagement (b1 b5 = 1, b2 b6 = 0, b1 b6 = 0)"""
    return frame(torque, ok=0, b1flags=0x20, b2flags=0, **kw)
