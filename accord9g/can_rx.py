"""CAN receive into the T2F app. FUN_214A0 (polled) reads the receive-history pointer CnRGPT (0x3FEE060): b1 = empty, b0 =
overflow, b15-8 = buffer m; then clears DN (MCTRL write 4), copies data+DLC from buffer m and calls handler table 0x7C00[m].
Each handler validates with FUN_1B4D8: Honda checksum (FUN_1B4A4: (nibblesum(ID)+8 + all data nibbles incl. checksum) & 0xF
== 0, checksum = low nibble of the last byte) and a 2-bit counter in bits 5-4 of the last byte that must change every frame.
Buffer m = mailbox index of the ID table at 0x7B40."""
import can_fg2, os
RGPT = 0x3FEE060
OWS0 = os.environ.get('RX_OWS0', '1') == '1'  # see RX.push; default since 12-04 (RX_OWS0=0 = the older model)
MAILBOX = {0x158: 0, 0x191: 1, 0x324: 2, 0x17C: 6, 0x156: 7, 0x091: 8, 0x1EA: 9, 0x1A4: 10, 0x1D0: 11, 0x1B0: 22,
           0x13C: 23, 0x1A6: 24, 0x328: 25, 0x1A5: 26, 0x222: 28}
def nib(x): return sum((x >> s) & 0xF for s in range(0, 32, 4))
def honda(cid, payload, counter):
    """payload = bytes without the last byte's counter/checksum bits; returns full frame with counter (b5-4) + checksum"""
    d = bytearray(payload); d[-1] = (d[-1] & 0xC0) | ((counter & 3) << 4)
    s = nib(cid) + 8 + sum((b >> 4) + (b & 0xF) for b in d)
    d[-1] |= (-s) & 0xF
    return bytes(d)
class RX:
    def __init__(self, c):
        self.c = c; self.q = []; self.data = {}; self.n = {}; self.overwritten = 0; self.dropped = 0; c._canrx = self
    def push(self, cid, payload):
        """aFCAN: one buffer per ID, the history list holds each buffer once. The T2F init configures every RX buffer with
        CnMCONFm OWS = 0 (manual U17666JJ2V0UD00 10.7.21): a frame arriving while the buffer is still unread (DN = 1) is DISCARDED
        and the old one kept. Default (12-04) models that; RX_OWS0=0 = the older model (newest overwrites), so runs before
        the fix (g26, rt11, p28 and earlier) stay reproducible. The sender's counter still advances for a dropped frame (it was on the bus)."""
        cnt = self.n.get(cid, 0); self.n[cid] = (cnt + 1) & 3; m = MAILBOX[cid]
        if m in self.data:
            if OWS0: self.dropped += 1; return
            self.overwritten += 1
        else: self.q.append(m)
        self.data[m] = honda(cid, payload, cnt)
    def access(self, a, n, w, v):
        if a == RGPT:
            if w: return True
            if not self.q: return 2
            m = self.q.pop(0); d = self.data.pop(m); regs = self.c._regs; b = can_fg2.BASE + 0x20 * m
            for i, x in enumerate(d): regs[b + i] = x
            regs[b + 8] = len(d); self.c._can.st[m] = (self.c._can.st[m] | 4)
            return m << 8
        return None
# ---- frame contents (stand-ins, Honda DBC layout where known). Periods in ticks (typical Honda rates if
# a tick is 1 ms). The app polls one frame per control pass (1 per tick: F4C0 -> ADC start -> F520 -> RX poll).
def frames(kph=60.0, rpm=1500, angle_raw=0):
    sp = int(kph * 100); ws = sp & 0x7FFF
    wsb = bytearray(8)                                   # WHEEL_SPEEDS: FL 7|15, FR 8|15 (+ RL/RR), checksum 59|4
    wsb[0] = ws >> 7; wsb[1] = ((ws & 0x7F) << 1) | (ws >> 14); wsb[2] = (ws >> 6) & 0xFF; wsb[3] = (ws & 0x3F) << 2
    return {
        0x158: (10, bytes([sp >> 8, sp & 0xFF, rpm >> 8, rpm & 0xFF, sp >> 8, sp & 0xFF, 0, 0])),      # ENGINE_DATA
        0x17C: (10, bytes([0, 0, rpm >> 8, rpm & 0xFF, 0, 0, 0, 0])),                                     # POWERTRAIN_DATA
        0x1D0: (20, bytes(wsb)),
        0x156: (10, bytes([(angle_raw >> 8) & 0xFF, angle_raw & 0xFF, 0, 0, 0x07, 0])),                  # STEERING_SENSORS, b4 status
        0x091: (10, bytes(8)), 0x1EA: (20, bytes(8)), 0x1A4: (20, bytes(8)), 0x191: (10, bytes(8)),
        0x324: (100, bytes(8)), 0x1B0: (20, bytes(7)), 0x13C: (10, bytes(8)), 0x1A6: (40, bytes(8)),
        0x328: (100, bytes(8)), 0x222: (100, bytes(8)),
    }
def tick(rx, ms, table):
    for cid, (period, payload) in table.items():
        if ms % period == 0: rx.push(cid, payload() if callable(payload) else payload)   # 12-03: callable = live payload
