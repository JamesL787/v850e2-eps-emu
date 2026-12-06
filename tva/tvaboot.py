"""TVA (V850E2/Px4 uPD70F3508, 2x V850E2M lockstep EPS controller) cold-boot runner.
Separate from the Fx4 model in v850emu/: reuses only the C core (v850emu/v850.py). Every peripheral starts as plain
write-back storage; every access is logged with its PC; behaviour is added only where the code depends on it (STANDINS).

Inputs (your own files, see tva/README.md):
  TVA_CODE   code flash, 1 MB (boot + application) read from your controller
  TVA_DATA   data flash dump, 64 KB on disk = 32 KB at 0x02000000, each 4-byte word followed by a 4-byte tag
  TVA_APP    optional plain (already decrypted) application payload loaded at TVA_APP_START over TVA_CODE
Memory map (Px4 HW manual Rev 1.00 Table 1-3/1-4, Fig 3-4): code 0x0-0xFFFFF, data flash 0x02000000-0x02007FFF,
RAM 0xFEDEC000-0xFEDFFFFF (80 KB), peripherals 0xFF400000-0xFF83FFFF and 0xFFFF5000-0xFFFFFFFF.
usage: python3 tva/tvaboot.py [max_steps]
"""
import os, sys, collections, struct, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(os.path.dirname(HERE), "v850emu"))
import v850, fcn


def _need(name, what):
    v = os.environ.get(name)
    if not v or not os.path.exists(v):
        raise SystemExit("set %s to %s (this repository ships no firmware; see tva/README.md)" % (name, what))
    return v


def code_path():
    return _need("TVA_CODE", "your 1 MB code-flash image")


def data_path():
    return _need("TVA_DATA", "your 64 KB tagged data-flash dump")
RAM_LO, RAM_HI = 0xFEDEC000, 0xFEE00000
DF_BASE = 0x02000000
GP, TP = 0xFEDF8000, 0x000BF000

STANDINS = {
    "dfc": DFC.__doc__ if False else "data-flash sequencer 0xFF434000, see DFC (instant, never fails, result DFC_RESULT)",
    "cal_overlay": "0xFA800000 8 KB RAM + 0xFA000000 regs; flash->RAM remap of 0xC6000/0xF8000 not applied (copies "
                   "identical to flash unless written; check with a write watch on 0xFA800000)",
    "clocks": "CPU 160 MHz / PCLK 80 MHz assumed (TVA_CPU_HZ / TVA_PCLK_HZ); core cycles are best-case counts",
    "dcra": "DCRA CRC unit per manual ch. 11 (FACT polynomials; COUT write = raw state)",
    "asic": "CSIH0 external chip: pipelined register file, reg 0x01 = 0x08 (IG on); real register map unknown",
    "tsg2": "TSG20/21 = period 2*CMP0 PCLK counts, valley irq if CTL4 bit5; duty/outputs/AD triggers not modelled",
    "ostm": "OSTM interval mode only", "pic_sst": "PIC simultaneous start for TAUA0/1, TSG20/21, OSTM0/1 only",
    "df_tag_window": "0x02100000+off (Px4 manual Fig. 3-4 Data flash ID-Tag area, 32 KB) returns the tag word the dump stores after data word off (0 written / FFFFFFFF "
                     "erased). Address range per the manual; tag-bit meaning inferred from the boot (0x2244 adds 0x100000 to the data address "
                     "and reads 4 bytes) and the dump's 1:1 word/tag layout.",
}


def detag(raw):
    """64 KB on-disk data flash -> 32 KB: each 4-byte data word is followed by a 4-byte tag (FFFFFFFF erased /
    00000000 written; verified uniform on the dump)."""
    assert len(raw) == 0x10000
    tags = [raw[i + 4:i + 8] for i in range(0, len(raw), 8)]
    assert all(t in (b"\xff" * 4, b"\0" * 4) for t in tags), "unexpected tag word"
    return b"".join(raw[i:i + 4] for i in range(0, len(raw), 8))


def tags(raw):
    """blank-flag window read by the boot data-flash library at DF_BASE+0x100000+off (bit0, 0x2244). TVA_TAG selects:
    'raw' = the dump's tag word as stored, 'inv' = inverted, 'data' = derived: blank (FFFFFFFF) iff the data word is
    FFFFFFFF, else 0 (STANDIN df_tag_window: the programmer's tag meaning is undocumented)."""
    mode = os.environ.get("TVA_TAG", "data")
    out = []
    for i in range(0, len(raw), 8):
        d, tg = raw[i:i + 4], raw[i + 4:i + 8]
        if mode == "raw": out.append(tg)
        elif mode == "inv": out.append(bytes(b ^ 0xFF for b in tg))
        else: out.append(b"\xff" * 4 if d == b"\xff" * 4 else b"\0" * 4)
    return b"".join(out)


def image():
    img = bytearray(open(code_path(), "rb").read()); assert len(img) == 0x100000
    app = os.environ.get("TVA_APP")
    if app:                                    # flash model: a plain payload replaces only the app area
        st = int(os.environ.get("TVA_APP_START", "0"), 0); a = open(app, "rb").read(); img[st:st + len(a)] = a
    return bytes(img)


class DFC:
    """STANDIN dfc: data-flash sequencer 0xFF434000 (reversed from boot 0x51A4-0x54D6; not in the Px4 manual).
    0x00 protect cmd (0xA5) then 0x08 mode written mode,~mode,mode; 0x04 protect error (reads 0 = ok);
    0x0C/0x10 start/end address; 0x14 command (bit7 start, bit4 acknowledge); 0x18 write 1,0 = clear status;
    0x1C status: bit9 done = start and not acknowledged, bit15 busy = 0, bit0/bit2 error = 0 (instant, never fails);
    0x54 result = DFC_RESULT (OPEN: meaning of bits 8-10; boot 0x545E tests &0x700 against 0x700 and 0)."""
    BASE = 0xFF434000
    def __init__(self, p):
        self.p = p
        p.rd[self.BASE + 0x1C] = self.status
        p.rd[self.BASE + 0x54] = lambda a, n: int(os.environ.get("DFC_RESULT", "0"), 0)
    def status(self, a, n):
        cmd = self.p._load(self.BASE + 0x14, 2)
        # bit9 = done for read/verify-type commands (0x86 then 0x96 ack, FUN_53xx); bit14 = done for program/erase-type
        # commands (FUN_5558 polls (status >> 15) carry = bit14 after cmd 0x81); both instant
        done = (cmd & 0x80) and not (cmd & 0x10)
        return ((1 << 9) | (1 << 14)) if done else 0


CPU_HZ = float(os.environ.get("TVA_CPU_HZ", 160e6))   # STANDIN clocks: CPU 160 MHz (Px4 max), PCLK 80 MHz
PCLK_HZ = float(os.environ.get("TVA_PCLK_HZ", 80e6))


class TAUA:
    """Timer array TAUA0/1 (Px4 manual ch. 13): CDRm +4m, CNTm 0x80+4m, TE 0x1C0, TS 0x1C4, TT 0x1C8 at the I/O base;
    CMORm +4m, TPS 0x40, BRS 0x44 at the config base. Count clock CK0..CK3 = PCLK/2^PRSk (CK3 also /(BRS+1)).
    Counters are computed from CPU cycles (down-count from CDR, reload, interval mode). Interrupt generation: irq(m)."""
    def __init__(self, p, unit, io, cfg, irq0):
        self.p, self.u, self.io, self.cfg, self.irq0 = p, unit, io, cfg, irq0; self.t0 = {}; self.fired = {}
        p.wr[io + 0x1C4] = self.ts; p.wr[io + 0x1C8] = self.tt; p.rd[io + 0x1C0] = lambda a, n: self.te()
        for m in range(16): p.rd[io + 0x80 + 4 * m] = (lambda m: lambda a, n: self.cnt(m))(m)
    def cyc_per_tick(self, m):
        cmor = self.p._load(self.cfg + 4 * m, 2); k = cmor >> 14; tps = self.p._load(self.cfg + 0x40, 2)
        div = 2 ** ((tps >> (4 * k)) & 0xF) * ((self.p._load(self.cfg + 0x44, 1) + 1) if k == 3 else 1)
        return CPU_HZ / PCLK_HZ * div
    def ts(self, a, n, v):
        for m in range(16):
            if v >> m & 1: self.t0[m] = self.p.c.s.cycles; self.fired[m] = 0
        return False
    def tt(self, a, n, v):
        for m in range(16):
            if v >> m & 1: self.t0.pop(m, None)
        return False
    def te(self): return sum(1 << m for m in self.t0)
    def period(self, m): return (self.p._load(self.io + 4 * m, 2) + 1) * self.cyc_per_tick(m)
    def due(self, m):
        """cycle of channel m's next INTTAUAnIm (interval mode: every CDR+1 ticks from start)"""
        k = self.fired.get(m, 0) + 1; return self.t0[m] + k * self.period(m)
    def update(self, now):
        for m in list(self.t0):
            mdbits = (self.p._load(self.cfg + 4 * m, 2) >> 1) & 0xF
            if mdbits != 0: continue           # only interval mode (MD=0000) raises periodic interrupts here
            while self.due(m) <= now:
                self.fired[m] = self.fired.get(m, 0) + 1; self.p.intc.raise_irq(self.irq0 + m)
    def next_event(self):
        ev = [self.due(m) for m in self.t0 if not (self.p._load(self.cfg + 4 * m, 2) >> 1) & 0xF]
        return min(ev) if ev else None
    def cnt(self, m):
        if m not in self.t0: return self.p._load(self.io + 0x80 + 4 * m, 2)
        cdr = self.p._load(self.io + 4 * m, 2); el = int((self.p.c.s.cycles - self.t0[m]) / self.cyc_per_tick(m))
        return cdr - el % (cdr + 1)


class Periodic:
    """base for timers that raise interrupts on a fixed period: start(now), stop(), events at t0 + k*period"""
    def __init__(self, p): self.p = p; self.t0 = None; self.k = 0
    def start(self, now=None):
        self.t0 = self.p.c.s.cycles if now is None else now; self.k = 0; self.on_start()
    def on_start(self): pass
    def stop(self): self.t0 = None
    def period(self): raise NotImplementedError
    def fire(self): raise NotImplementedError
    def next_event(self):
        return None if self.t0 is None else self.t0 + (self.k + 1) * self.period()
    def update(self, now):
        while self.t0 is not None and self.t0 + (self.k + 1) * self.period() <= now:
            self.k += 1; self.fire()


class TSG2(Periodic):
    """TSG2n PWM timer (manual ch. 15): carrier on PCLK, period = TSnCMP0 counts (see period(); STANDIN: exact end
    counts per Table 15 not modelled). Valley interrupt (INTTSG2nIVLY) each period if TSnCTL4.VIE (bit5); peak
    interrupt (INTTSG2nIPEK) half a period later if bit6 (STANDIN bit assignment). Start: TSnTRG0 bit0 or PIC.
    A/D trigger (STANDIN): a non-zero write to TSnCTL5 (+0x08) arms one ADCA0 scan-group-1 conversion at the next
    valley, ending in INTADCA0I1 (adc_irq) ADC_DELAY_S later (STANDIN 20 us; FACT order from the valley ISR's 8-slot
    schedule: slot 7 arms (FUN_618C0), slot 0 = the triggering valley clears RF 87-89 + unmasks ch 88 (FUN_618D4)
    before the conversion ends, slot 2 checks (FUN_6166A)). FACT: the 1 ms task FUN_618FA/FUN_618CE writes CTL5 = 4 and unmasks ch 88;
    the ISR FUN_6404C clears CTL5, reads the group-1 results, runs the sampled path and sets gp-0x2ABC (checked by
    FUN_6166A -> gp-0x2BB4 -> event 29). Trigger edge / conversion delay inside the period not modelled."""
    def __init__(self, p, base1, valley_irq, peak_irq, adc_irq=None):
        super().__init__(p); self.b1, self.virq, self.pirq, self.airq = base1, valley_irq, peak_irq, adc_irq
        self.ad_armed = False; self.ad_due = None
        def ctl5(a, n, v): self.ad_armed = bool(v & 0xFFFF)
        p.wr[base1 + 0x08] = ctl5
        p.wr[base1 + 0x30] = lambda a, n, v: (self.start() if v & 1 else None) and False
        p.wr[base1 + 0x34] = lambda a, n, v: (self.stop() if v & 1 else None) and False
    # period = CMP0 PCLK counts (FACT-derived 12-03 s6): CMP0 = 5000 -> 62.5 us = 16 kHz. Evidence: the motor-speed
    # routine FUN_68F52 (valley-schedule rate) converts the per-call 14-bit angle step with x120000/16384 = rpm only
    # at 2 kHz (= 16 kHz / 8 slots); the phase-voltage captures use the same 5000-count period; with 2*CMP0 (8 kHz)
    # the emulated 0x18F motor speed read 2x the car's per unit steering rate on every recorded route.
    def period(self): return max(1, self.p._load(self.b1 + 0x58, 4) & 0xFFFF) * CPU_HZ / PCLK_HZ
    def fire(self):
        ctl4 = self.p._load(self.b1 + 0x7C, 4)
        if ctl4 & 0x20: self.p.intc.raise_irq(self.virq)
        if self.ad_armed and self.airq is not None:
            self.ad_armed = False; self.ad_due = self.p.c.s.cycles + self.ADC_DELAY_S * CPU_HZ
    ADC_DELAY_S = 20e-6
    def next_event(self):
        e = super().next_event()
        return e if self.ad_due is None else (self.ad_due if e is None else min(e, self.ad_due))
    def update(self, now):
        super().update(now)
        if self.ad_due is not None and now >= self.ad_due:
            self.ad_due = None; self.p.intc.raise_irq(self.airq)


class OSTM(Periodic):
    """OS timer (manual ch. 17): CMP +0, CNT +4, TE +0x10, TS +0x14, TT +0x18 (I/O base), CTL at cfg base +0x20.
    Interval mode (CTL bit1 = 0): period CMP+1 PCLK counts, interrupt each expiry, and at start if CTL bit0."""
    def __init__(self, p, io, cfg, irq):
        super().__init__(p); self.io, self.cfg, self.irq = io, cfg, irq
        p.wr[io + 0x14] = lambda a, n, v: (self.start() if v & 1 else None) and False
        p.wr[io + 0x18] = lambda a, n, v: (self.stop() if v & 1 else None) and False
        p.rd[io + 0x10] = lambda a, n: int(self.t0 is not None)
        p.rd[io + 0x04] = lambda a, n: self.cnt()
    def period(self): return (self.p._load(self.io, 4) + 1) * CPU_HZ / PCLK_HZ
    def on_start(self):
        if self.p._load(self.cfg, 1) & 1: self.p.intc.raise_irq(self.irq)
    def fire(self): self.p.intc.raise_irq(self.irq)
    def cnt(self):
        if self.t0 is None: return self.p._load(self.io + 4, 4)
        el = (self.p.c.s.cycles - self.t0) % self.period()
        return int(self.p._load(self.io, 4) - el * PCLK_HZ / CPU_HZ)


class DCRA:
    """Data CRC unit (manual ch. 11): CIN base0+0, COUT base0+4, CTL base1+0x20 (bit0 POL: 0 CRC-32 Ethernet,
    LSB-first bytes, COUT reads state ^ FFFFFFFF; 1 CRC-16 CCITT 0x1021, MSB-first, no xor; bits 2:1 ISZ 32/16/8)."""
    def __init__(self, p, b0, b1):
        self.p, self.b0, self.b1 = p, b0, b1; self.st = 0xFFFFFFFF
        p.wr[b0] = self.cin; p.wr[b0 + 4] = self.cout_w; p.rd[b0 + 4] = self.cout_r
    def ctl(self): return self.p._load(self.b1 + 0x20, 1)
    def cout_w(self, a, n, v): self.st = v & 0xFFFFFFFF; return False
    def cout_r(self, a, n):
        return (self.st ^ 0xFFFFFFFF) if not self.ctl() & 1 else self.st & 0xFFFF
    def cin(self, a, n, v):
        c = self.ctl(); nb = {0: 4, 1: 2, 2: 1}.get((c >> 1) & 3, 4)
        if not c & 1:                                          # CRC-32 reflected (zlib), LSB first
            s = self.st
            for k in range(nb):
                s ^= (v >> (8 * k)) & 0xFF
                for _ in range(8): s = (s >> 1) ^ (0xEDB88320 if s & 1 else 0)
            self.st = s
        else:                                                  # CRC-16 CCITT, MSB first
            s = self.st & 0xFFFF
            for k in reversed(range(nb)):
                s ^= ((v >> (8 * k)) & 0xFF) << 8
                for _ in range(8): s = ((s << 1) ^ 0x1021) & 0xFFFF if s & 0x8000 else (s << 1) & 0xFFFF
            self.st = s
        return False


class ASIC:
    """STANDIN asic (black box, chip = ZFLS/Bosch power ASIC, part unknown): CSIH0 (0xFFFFE000; TX0H +0x8C, RX0H
    +0x94, STR0 +0x04 bits 31:24 = RX count, bit7 busy, bit5 error; STCR0 +0x08 = 0x100 clears RX).
    Frames: 16-bit [command byte (even parity) | data]; the chip answers in the same frame, valid reply
    (r & 0xF900) == 0xA800, data = low byte (driver FUN_5A3A0 / FUN_5A408).
    Read vs write per command byte from the static call-site scan (READ_CMDS = calls with a result pointer).
    Writes are stored; reads return READ_VAL[cmd] (derived from the checks that read them) or an ECHO of a write
    command, else 0."""
    READ_CMDS = {0x05, 0x06, 0x0A, 0x0C, 0x11, 0x14, 0x18, 0x22, 0x24, 0x28, 0x2B, 0x2E, 0x30, 0x33, 0x36, 0x39,
                 0x3A, 0x3C, 0x44, 0x48, 0x4E, 0x50, 0x53, 0x55, 0x56, 0x59, 0x5A, 0x5C, 0x5F, 0x66, 0x6C, 0x71,
                 0x78, 0x81, 0x82, 0x87, 0x8E, 0x96, 0xA3, 0xA5, 0xAA, 0xAC, 0xAF, 0xB2, 0xC0, 0xC5, 0xD7, 0xDD,
                 0xDE, 0xE2, 0xEE, 0xF5}
    READ_VAL = {0x81: 0x08,     # IG/wake (bit3): FUN_5D9C2 -> event 0 -> state 1 -> 3
                0x30: 0x40}     # (0x30 = readback of write reg 0xDB, see reply) bit6 set: FUN_63A90 publishes gp-0x4F0A only then (event 34 stuck check)
    ECHO = {0xAA: 0xA9}         # FUN_5E8C8 writes A9vv, FUN_5E8D8 reads AA00 back ((v & 0x1E) == 2, event 14)
    # configuration readbacks checked by FUN_64438 (FACT, 12-04): a mismatch sets gp-0x4E74 (ASIC health), which
    # makes the boot drop the EEPROM steering neutral (gp-0x6772 -> 2, relearn) -> stock LKAS off. Values from cal.
    @staticmethod
    def cal_readbacks():
        img = open(code_path(), "rb").read(); h = lambda o: struct.unpack_from("<H", img, TP + o)[0]
        return {0xAC: 0x0F,                                  # FUN_5DEF8 must be 0xF (else code 0xB)
                0xD7: img[TP + 0x59E8],                      # FUN_5DF26 vs tp+0x59E8 (code 0x11)
                0x5F: img[TP + 0x59E7],                      # FUN_5DE22 vs tp+0x59E7 (code 0x12)
                0x5A: 0x03,                                  # FUN_5DE7E bits 1:0 = 3 (code 0x13)
                0xDD: img[TP + 0x59E9],                      # FUN_5DECA vs tp+0x59E9 (code 0x10)
                0x87: h(0x59DE) & 0xFF, 0x53: (h(0x59DE) >> 8) & 0xF,    # FUN_5E050 / FUN_5E022 (rewrite only)
                0x6C: h(0x59DC) & 0xFF, 0x55: (h(0x59DC) >> 8) & 0xF}    # FUN_5DFF4 / FUN_5DFC6 (rewrite only)
    def __init__(self, p, base=0xFFFFE000):
        self.p, self.b = p, base; self.rx = collections.deque(); self.w = {}; self.log = collections.Counter()
        self.unknown = collections.Counter(); self.READ_VAL = {**self.READ_VAL, **self.cal_readbacks()}
        p.wr[base + 0x8C] = self.tx; p.rd[base + 0x94] = self.rxr; p.rd[base + 0x04] = self.st
        p.wr[base + 0x08] = self.stc
    def reply(self, cmd):
        c, d = cmd >> 8, cmd & 0xFF
        if c in self.READ_CMDS:
            if c in self.ECHO: v = self.w.get(self.ECHO[c], 0)
            elif c == 0x30: v = 0x40 | (self.w.get(0xDB, 0) & 0xBF)   # reads back control reg 0xDB (bits 1:0 = RPS power)
            elif c in (0x78, 0x56, 0x71, 0x50) and getattr(self.p, "turn_counts", None):
                # motor-turn counters the ASIC keeps while the car is off (FACT, FUN_5DC7C / FUN_5DCC8: A = 0x78 low byte
                # + 0x56 low nibble sign-extended -> gp-0x2CF4, B = 0x71 + 0x50 -> gp-0x2CF2; FUN_3D1F8 rebuilds the
                # absolute position gp-0x6CC4 = gp-0x4EC6 + (cnt >> 1) * 2048 - gp+0x6468, cnt = A (quadrant 0), B (1),
                # A-1 (2), B-1 (3)). Values from the plant: see KinematicPlant.turn_counts.
                A, B = self.p.turn_counts()
                v = {0x78: A & 0xFF, 0x56: (A >> 8) & 0xF, 0x71: B & 0xFF, 0x50: (B >> 8) & 0xF}[c]
            else: v = self.READ_VAL.get(c, 0)
        else:
            self.w[c] = d; v = d
        return 0xA800 | (v & 0xFF)
    def tx(self, a, n, v):
        v &= 0xFFFF; self.log[v] += 1
        self.rx.append(self.reply(v))
        while len(self.rx) > 128: self.rx.popleft()      # CSIH0 buffer memory: the driver queues up to 0x80 commands
        return False
    def rxr(self, a, n): return self.rx.popleft() if self.rx else 0
    def st(self, a, n): return min(len(self.rx), 255) << 24
    def stc(self, a, n, v):
        if v & 0x100: self.rx.clear()
        return False


class RotorSensors(Periodic):
    """STANDIN rotor-position sensors RPS1/RPS2 (KFC_RPS_SENS1/2): receive-only UARTs (UARTH0 -> DMA ch0 -> gp-0x5C8,
    UARTH2 -> DMA ch1 -> gp-0x5F8, 0x30-byte buffers, parser FUN_7007C ~1 kHz re-arms DTC = 0x30).
    Wire frame (FACT, decoder FUN_6FF68 + CRC FUN_6B5A2): 4 data bytes, each sent as two UART bytes
      b1 = (v & 0x0F) << 4 | i << 2 | crc_bit << 1 (bit0 = 0),  b2 = (v & 0xF0) | 1
    crc = 6-bit table CRC over the data with byte0 & 0xCF (init 0x20, table tp-0x2B1C); crc bits 5:4 go into data
    byte0 bits 5:4, crc bits 3:0 into the b1 crc_bits of bytes 0..3; byte0 bits 7:6 == 11 = sensor error (0x11).
    Sensor protocol (FACT, state machine FUN_829E2, gp-0x2828[ch] 1..10):
      power: ASIC reg 0xDB bit ch (FUN_6FF00 -> FUN_5DB02); the app drops it on any protocol error and re-powers
      startup: frames with byte0 low nibble 8..F carry the sensor's trim data, in order:
        8: CRC-16 CCITT (init 0, DCRA) of the trim fields -> b1 = hi, b3 = lo (checked after F against FUN_7EA5A)
        9: b1 s8 gain -> gp-0x506C = (b1*0xCB66 >> 14) + 0x400, b2/b3 -> gp-0x4F8A/0x4F88
        A: b1 s8 -> gp-0x507C = b1 + 0x400 (cos scale Q10), b2/b3 -> sin offset hi nibble / cos offset s12 (0x5068)
        B: b1 -> sin offset lo (0x5064), b2 + b3 bits 2:0 -> gp-0x505C s11, b3 bits 6:3 -> gp-0x4E9C (bit0: stuck check)
        C/D: gp-0x25CC/0x25C8/0x25C0 (0x25C0 == 1 adds D fields to the CRC), E: CRC compute, F: CRC check
      run: byte0 bit3 = 0, bits 1:0 rolling counter (same value twice -> status 10), bits 3:2 status;
        sin = s12 (b1 hi nibble, b2) -> gp-0x5060, cos = s12 (b1 lo nibble, b3) -> gp-0x5074;
        angle = atan2(sin - off_s, (cos - off_c) * scale >> 10) (FUN_7E874 -> gp-0x5048).
    ROLE (FACT, FUN_7F568): the selected channel (gp-0x27FA) is the TORQUE sensor: torque gp-0x4F60 = angle of its
    trimmed (sin, cos) vector (FUN_6AF38) * trim gain gp-0x25D4 >> 10, limited (FUN_7F300). Fit with neutral trim:
    gp-0x4F60 = 106.67 * (angle_deg - 45), 0x18F STEER_TORQUE_SENSOR = -(gp-0x4F60 * 125 >> 7) -> zero torque at
    45 deg (angle 0x2000); set_torque(t) takes 0x18F units. Beyond about 202 deg the app rejects it (status 3).
    Trim values here: all neutral (gain/scale 1.0, offsets 0, no stuck check, 0x25C0 = 0); the real sensors' trim is
    unknown (OPEN). STARTUP_MS of silence after power-on is a guess. Angle source: self.angle[ch] (16-bit, 0x10000 =
    one sensor revolution), set by the motor plant."""
    PERIOD_S = 0.001
    STARTUP_MS = 2
    AMP = 1600                                       # sin/cos amplitude in s12 counts (OPEN, any value < 2048 decodes)
    CH = ((0xFFFF7324, 0xFFFF7332, 0xFFFF733A), (0xFFFF7354, 0xFFFF7362, 0xFFFF736A))   # DDA, DTC, DTS per DMA ch
    TRIM = {9: (0, 0, 0), 0xA: (0, 0, 0), 0xB: (0, 0, 0), 0xC: (0, 0, 0), 0xD: (0, 0, 0), 0xE: (0, 0, 0), 0xF: (0, 0, 0)}
    def __init__(self, p):
        super().__init__(p); self.cnt = [0, 0]; self.angle = [0x2000, 0x2000]; self.seq = [None, None]; self.pwr = [0, 0]
        self.noise = [0, 0]
        img = open(code_path(), "rb").read(); self.T = img[TP - 0x2B1C:TP - 0x2B1C + 256]
        self.trim_crc = self.crc16(self.trim_bytes())
    TQ_PER_DEG = 106.67 * 125 / 128                  # 0x18F torque units per sensor degree (fit, neutral trim)
    def set_torque(self, t18f):
        """driver torque in 0x18F STEER_TORQUE_SENSOR units (positive = car's sign) -> both channels' angle"""
        a = int(round((45.0 - t18f / self.TQ_PER_DEG) / 360.0 * 65536)) & 0xFFFF
        self.angle = [a, a]
    @staticmethod
    def crc16(bs):
        s = 0
        for b in bs:
            s ^= b << 8
            for _ in range(8): s = ((s << 1) ^ 0x1021) & 0xFFFF if s & 0x8000 else (s << 1) & 0xFFFF
        return s
    def trim_bytes(self):
        """the field order FUN_7EA5A feeds the CRC (little-endian halfwords), for the neutral TRIM above"""
        T = self.TRIM; s8 = lambda v: v - 256 if v & 0x80 else v; h = lambda v: [v & 0xFF, (v >> 8) & 0xFF]
        g = ((s8(T[9][0]) * 0xCB66) >> 14) + 0x400
        assert all(v == 0 for k in (0xA, 0xB, 0xC, 0xD) for v in T[k]), "only neutral trim is encoded"
        return [0] + h(8) + h(0) + h(0) + [T[9][1], T[9][2]] + h(0x400) + h(0) + h(g & 0xFFFF) + h(0) + [0] + h(0)
    def crc(self, data):
        c = 0x20
        for b in data: c = self.T[(b ^ (c << 2)) & 0xFF]
        return c
    def data(self, k):
        s = self.seq[k]
        if s is None or s < 0: return None                     # unpowered or starting up: silent line
        if s < 8:                                              # startup trim frames 8..F
            t = 8 + s
            if t == 8: return [8, self.trim_crc >> 8, 0, self.trim_crc & 0xFF]
            return [t] + list(self.TRIM[t])
        import math
        th = 2 * math.pi * ((self.angle[k] & 0xFFFF) / 65536.0)
        n = self.noise[k] = (self.noise[k] + 1) % 3            # +-1 count so sin/cos never repeat exactly
        si = int(round(self.AMP * math.sin(th))) + n - 1; co = int(round(self.AMP * math.cos(th))) - n + 1
        si &= 0xFFF; co &= 0xFFF
        return [self.cnt[k] & 3, ((si >> 8) << 4) | (co >> 8), si & 0xFF, co & 0xFF]
    def frame(self, d):
        d = list(d); c = self.crc([d[0] & 0xCF] + d[1:]); d[0] = (d[0] & 0xCF) | (c & 0x30)
        out = []
        for i, v in enumerate(d):
            bit = (c >> (3 - i)) & 1
            out += [((v & 0x0F) << 4) | (i << 2) | (bit << 1), (v & 0xF0) | 1]
        return out
    def period(self): return self.PERIOD_S * CPU_HZ
    def fire(self):
        reg = self.p.asic.w.get(0xDB, 0)
        for k, (dda, dtc, dts) in enumerate(self.CH):
            on = (reg >> k) & 1
            if on and not self.pwr[k]: self.seq[k] = -self.STARTUP_MS
            if not on: self.seq[k] = None
            self.pwr[k] = on
            d = self.data(k)
            if self.seq[k] is not None: self.seq[k] += 1
            if d is None: continue
            if self.seq[k] > 8: self.cnt[k] += 1
            left = self.p._load(dtc, 2); dst = self.p._load(dda, 4)
            if not dst: continue
            for b in self.frame(d):
                if left == 0: break
                self.p.c.write(dst + (0x30 - left), 1, b); left -= 1
            self.p._store(dtc, 2, left)


class Inverter:
    """STANDIN inverter / phase-voltage feedback: TAUA0 CDR1/3/5 (CMOR 0x020C pulse-width capture, 80 MHz counts,
    period 5000) measure each phase comparator's low time; the app computes gp-0x4E94/92/90 = (5000 - w) * 10.24 - 256
    (FUN_6195E). Power-stage tests (FACT): driver off (P3.2 = pin 5 low) -> all phases read high (> 0xC600,
    FUN_6EEFE); driver on -> measured follows the commanded duty (FUN_6EB04). Duty fraction from TSG20 compares
    CMPU/V/W (0xFFFFCCB0/B4/B8): duty = 1 - CMP/5160 (FACT: duty 0 -> 5160, 0x6400 = 50 % -> 2580).
    Phase order ch1/3/5 = U/V/W assumed (OPEN). No motor, no currents, no dead time."""
    CMP = {1: 0xFFFFCCB0, 3: 0xFFFFCCB4, 5: 0xFFFFCCB8}
    def __init__(self, p):
        self.p = p
        for m in (1, 3, 5): p.rd[0xFFFFC400 + 4 * m] = (lambda m: lambda a, n: self.capture(m))(m)
    def high_fraction(self, m):
        port3 = self.p.port.get(3, 0)
        if not (port3 >> 2) & 1:                                       # gate driver disabled
            # P3.3 clear (power-stage self-tests, 0.11-0.18 s): phases pulled high (FACT, FUN_6EEFE expects high).
            # P3.3 set (normal running; the offset re-calibration FUN_69B8E turns the driver off at 50 % duty):
            # STANDIN phases float at Vdc/2 plus the motor's back-EMF (event 19 compares them with the 50 % duty).
            if not (port3 >> 3) & 1: return 1.0
            mot = getattr(self.p, "motor", None)
            if mot is None: return 0.5
            vdc = self.p.c.read(GP - 0x618, 2) * 0.1 or 12.0
            th = mot.theta_e(); k = {1: 0, 3: 1, 5: 2}[m]
            e = -mot.w * mot.PSI * math.sin(th - 2 * math.pi * k / 3)
            return max(0.0, min(1.0, 0.5 + e / vdc))
        cmp_ = self.p._load(self.CMP[m], 2)
        return max(0.0, min(1.0, 1.0 - cmp_ / 5160.0))
    def capture(self, m):
        # 0 would mean "no edge captured" (the app then reads the level from a pin flag gp-0x2B8D, not modelled)
        return max(1, min(4999, int(round(5000 * (1.0 - self.high_fraction(m))))))


class GateFeedback:
    """STANDIN gate-driver feedback chip on CSIH1 (0xFFFFE100: TX0H +0x8C, RX0H +0x94, STR0 +0x04). Driver FUN_62F1A /
    FUN_62CC6 (FACT): one 16-bit frame per tick, pipelined (reply to command k arrives with command k+1); the reply's top 3 bits must equal the command's; commands with
    top <= 0x8000 must be echoed exactly; for reads the reply (top | data) becomes gp-0x2B20; 0, 0xFFFF and 0xE800
    are invalid. Power-stage test FUN_6EC4C switches one FET gate at a time (P1 bits 1..6, pin ids 0x11..0x16) and
    expects feedback bits pin 0x12->0x04, 0x14->0x02, 0x16->0x01, 0x11->0x20, 0x13->0x10, 0x15->0x08.
    Model: feedback bit set when that pin is in PWM alternate mode (PMC1 0xFFFF8404) or driven high (PSR1 0xFFFF8104
    set/reset writes: upper half = mask, lower = level)."""
    MAP = {2: 0x04, 4: 0x02, 6: 0x01, 1: 0x20, 3: 0x10, 5: 0x08}     # P1 bit -> feedback bit
    def __init__(self, p, base=0xFFFFE100):
        self.p, self.b = p, base; self.reply = 0; self.p1 = 0; self.log = collections.Counter()
        p.wr[base + 0x8C] = self.tx; p.rd[base + 0x94] = lambda a, n: self.reply; p.rd[base + 0x04] = lambda a, n: 0
    def psr1(self, a, n, v):
        m = (v >> 16) & 0xFFFF; self.p1 = (self.p1 & ~m) | (v & m); self.p._store(0xFFFF8004, 2, self.p1); return False
    def feedback(self):
        pmc = self.p._load(0xFFFF8404, 2); f = 0
        for bit, fb in self.MAP.items():
            if (pmc >> bit) & 1 or (self.p1 >> bit) & 1: f |= fb
        return f
    def respond(self, v):
        top = v & 0xE000
        if top == 0x4000: self.mode = v                 # mode writes seen: 0x4480 / 0x4440 / 0x4C00
        mode = getattr(self, "mode", 0x4C00)
        # read data per mode (derived from the tests): 0x4480 gate-walk -> phase bits (FUN_6EC4C), 0x4440 -> bit9
        # (FUN_6EE52), otherwise 0 = no fault bits ((r & 0x1FFF) == 0, FUN_6FA28)
        data = self.feedback() if mode == 0x4480 else 0x200 if mode == 0x4440 else 0
        r = v if top <= 0x8000 else (top | data)
        return r ^ 0x0040 if r in (0, 0xFFFF, 0xE800) else r
    def tx(self, a, n, v):
        # pipelined (FACT, FUN_62F1A): the frame that carries command k returns the answer to command k-1
        v &= 0xFFFF; self.log[v] += 1
        self.reply = self.respond(self.prev) if getattr(self, "prev", None) is not None else 0
        self.prev = v
        return False


class PIC:
    """simultaneous start (manual 26.4.1): PIC0SST 0xFFFFDB04 bit0 starts every unit enabled in PIC0SSER0 (TAUA0
    ch), SSER1 (TAUA1 ch), SSER2 (bit8 TSG20, bit9 TSG21, bit12 OSTM0, bit13 OSTM1; TAUJ/TPBA/ENCA not modelled)."""
    def __init__(self, p):
        self.p = p; p.wr[0xFFFFDB04] = self.sst
    def sst(self, a, n, v):
        if not v & 1: return False
        p = self.p; now = p.c.s.cycles
        for u, reg in ((0, 0xFF81C080), (1, 0xFF81C084)):
            m = p._load(reg, 2)
            if m: p.taua[u].ts(0, 2, m)
        e2 = p._load(0xFF81C088, 2)
        if e2 >> 8 & 1: p.tsg[0].start(now)
        if e2 >> 9 & 1: p.tsg[1].start(now)
        if e2 >> 12 & 1: p.ostm[0].start(now)
        if e2 >> 13 & 1: p.ostm[1].start(now)
        return False


import json
EIINT = {int(k): v for k, v in json.load(open(os.path.join(HERE, "eiint_px4.json"))).items()}


class INTC:
    """Px4 INTC (manual 4.3): ICn = 0xFFFF6000+2n (RF bit12, MK bit7, P bits 3:0, 16 levels), IMRm = 0xFFFF6400+2m
    (mirror of MK of channels 16m..16m+15), ISPR 0xFFFF6440 (in-service levels), PMR 0xFFFF6448 (masked levels).
    Handler = exception base + 0x80 + 0x10n (core applies EH_BASE / RINT). Accept: RF cleared, ISPR bit set; EIRET
    from an interrupt clears the highest-priority ISPR bit."""
    IC, IMR, ISPR, PMR = 0xFFFF6000, 0xFFFF6400, 0xFFFF6440, 0xFFFF6448
    def __init__(self, p):
        self.p = p; self.offered = None; self.stack = []; self.eiret_seen = 0; self.count = collections.Counter()
        for n in range(256):
            self.p.mem.setdefault(self.IC + 2 * n, 0x8F); self.p.mem.setdefault(self.IC + 2 * n + 1, 0)
        for m in range(13): self.p._store(self.IMR + 2 * m, 2, 0xFFFF)
        for a in range(self.IMR, self.IMR + 26): p.wr[a] = self.imr_write
        p.rd[self.ISPR] = lambda a, n: sum(1 << l for l in set(self.stack))
    def ic(self, n): return self.p._load(self.IC + 2 * n, 2)
    def imr_write(self, a, n, v):
        self.p._store(a, n, v)
        for byte in range(n):
            ba = a + byte; bv = (v >> (8 * byte)) & 0xFF; ch0 = (ba - self.IMR) * 8
            for k in range(8):
                ch = ch0 + k; icl = self.p.mem.get(self.IC + 2 * ch, 0x8F)
                self.p.mem[self.IC + 2 * ch] = (icl | 0x80) if bv >> k & 1 else (icl & ~0x80)
        return False
    def raise_irq(self, n):
        self.p.mem[self.IC + 2 * n + 1] = self.p.mem.get(self.IC + 2 * n + 1, 0) | 0x10
    def eiret_sync(self):
        c = self.p.c
        while self.eiret_seen < c.s.eiret_n:
            self.eiret_seen += 1
            if self.stack: self.stack.remove(min(self.stack))
    def offer(self):
        self.eiret_sync(); best = None; pmr = self.p._load(self.PMR, 2)
        cur = min(self.stack) if self.stack else 16
        for n in range(200):
            hi = self.p.mem.get(self.IC + 2 * n + 1, 0)
            if not hi & 0x10: continue
            lo = self.p.mem.get(self.IC + 2 * n, 0x8F)
            if lo & 0x80: continue
            pri = lo & 0xF
            if pri >= cur or pmr >> pri & 1: continue
            if best is None or pri < best[0]: best = (pri, n)
        c = self.p.c
        if best is None:
            if self.offered is not None: c.irq_clear(); self.offered = None
            return
        if self.offered != best[1]:
            n = best[1]; c.irq(0x80 + 0x10 * n, 0x80 + 0x10 * n); self.offered = n
    def accepted(self):
        n = self.offered; self.offered = None
        if n is None: return
        self.p.mem[self.IC + 2 * n + 1] &= ~0x10; self.stack.append(self.ic(n) & 0xF); self.count[n] += 1


class TVAFCN(fcn.FCN):
    """fcn.FCN with the TVA's mask registers: the app writes CMMKCTLnnH halfwords (0x8300 + 8*(n-1)); mask k (1-based)
    = low half at 0x8300 + 0x10*(k-1), high half at +8 (e.g. k=2: 0xFFFF | 0x0001<<16 for the 0x18DAxxxx diag
    buffers). The Pilot model reads the 32-bit view at 0x10300 instead (unchanged there)."""
    def _mask(self, k):
        if not k: return 0
        w = self.r[0x10300 + 0x10 * (k - 1)]
        if w: return w
        o = 0x8300 + 0x10 * (k - 1)
        return (self.r[o] & 0xFFFF) | (self.r[o + 8] & 0xFFFF) << 16


class Periph:
    """plain storage + access log; behaviour hooks register per address"""
    def __init__(self, c):
        self.c = c; self.mem = {}; self.log = collections.Counter(); self.first = {}
        self.rd, self.wr = {}, {}          # addr -> fn
        self.handlers = []                 # (lo, hi, fn(a, n, w, v)) whole-module models (fcn.FCN)
    def _load(self, a, n):
        return sum(self.mem.get(a + i, 0) << (8 * i) for i in range(n))
    def _store(self, a, n, v):
        for i in range(n): self.mem[a + i] = (v >> (8 * i)) & 0xFF
    def __call__(self, a, n, w, v):
        if not (0xFF400000 <= a < 0xFF840000 or 0xFFFF5000 <= a <= 0xFFFFFFFF): return None
        pc = self.c.s.pc; k = (a, n, w); self.log[(a, n, w, pc)] += 1
        if k not in self.first: self.first[k] = (pc, v, self.c.s.cycles)
        for lo, hi, fn in self.handlers:
            if lo <= a < hi: return fn(a, n, w, v)
        if w:
            f = self.wr.get(a)
            if f and f(a, n, v) is False: return 0
            self._store(a, n, v); return 0
        f = self.rd.get(a)
        r = f(a, n) if f else None
        return self._load(a, n) if r is None else r
    def report(self, k=60):
        by = collections.Counter()
        for (a, n, w, pc), m in self.log.items(): by[(a, n, w)] += m
        out = []
        for (a, n, w), m in sorted(by.items()):
            out.append("%08x %d %s n=%-7d first pc %08x val %08x" % (a, n, "W" if w else "R", m, self.first[(a, n, w)][0],
                       self.first[(a, n, w)][1]))
        return "\n".join(out[:k] if k else out)


class MotorElectrical(Periodic):
    """STANDIN electrical PMSM (opt-in TVA_MOTOR=1): phase currents from the PWM duties with back-EMF, so the firmware's
    current loop and its voltage-angle cross-check (COMP_L1, gp-0x4EE6) see a consistent motor.
    Constants: pole pairs 4 (FACT, tp+0x6574), R 0.016 ohm, Ld 70 uH, Lq 68 uH, psi 7.66 mWb
    (INFERENCE from the firmware's own motor-model floats). Vdc = battery (gp-0x618 * 0.1 V).
    Duty (FACT, FUN_6C5CE): CMPx = P - d*P with P = CMP0 + 160 -> d = 1 - CMPx / (CMP0 + 160).
    Electrical angle: theta_e = 4 * mech, mech = firmware motor angle (gp-0x4ED8 = 2A2A - rotor cal offset, 14 bit)
    reconstructed from the plant angle: 2A2A = theta_deg * 16384/360, cal offset ROTOR_OFS (read at start from RAM
    gp-0x2A2A - gp-0x4ED8). DELTA (deg electrical) and ORDER (which phase ADC n1 measures) are conventions fitted
    empirically (env TVA_MCONV "delta,order"). Current sense (FACT FUN_699EA): Iu = (off - raw12(n0)) * gain,
    I(n1) = (off - raw12(n1)) * gain, slot gp-0x4E56, offset gp-0x508C/0x5084[slot], gain gp-0x4E3C/0x4E2C[slot].
    Kinematic: the rotor follows the plant's angle (p.motor_abs); produced torque is computed (self.torque) but does
    not move the rotor. Gate driver off (P3.2 low) -> currents forced to 0."""
    P, R, LD, LQ, PSI = 4, 0.016, 70e-6, 68e-6, 0.00766
    I0 = 0.3
    SUB = 4
    def __init__(self, p):
        super().__init__(p)
        conv = os.environ.get("TVA_MCONV", "0,W").split(",")
        self.delta = math.radians(float(conv[0])); self.order = conv[1] if len(conv) > 1 else "W"
        self.id = self.iq = 0.0; self.prev = None; self.w = 0.0; self.torque = 0.0; self.ofs = None
        self.iabc = (0.0, 0.0, 0.0)
    def period(self): return 5000 * CPU_HZ / PCLK_HZ        # fixed 62.5 us (CMP0 is 0 until the PWM is set up)
    def target(self, theta_deg, vel_dps):
        """smooth rotor: angle = theta + vel * (t - t_set), advanced every PWM period (avoids 1 ms angle steps)"""
        self.tgt = (theta_deg, vel_dps, self.p.c.s.cycles)
    def theta_e(self):
        c = self.p.c
        if self.ofs is None:
            self.ofs = (c.read(GP - 0x2A2A, 2) - c.read(GP - 0x4ED8, 2)) & 0x3FFF
        mech14 = (self.p.motor_abs * 16384.0 / 360.0 - self.ofs)
        return self.P * mech14 * 2 * math.pi / 16384.0 + self.delta
    def duties(self):
        P = (self.p._load(0xFFFFCC58, 4) & 0xFFFF) + 160
        return [max(0.0, min(1.0, 1.0 - self.p._load(a, 2) / P)) for a in (0xFFFFCCB0, 0xFFFFCCB4, 0xFFFFCCB8)]
    def fire(self):
        p = self.p; c = p.c; dt = self.period() / CPU_HZ
        tgt = getattr(self, "tgt", None)
        if tgt is not None: p.set_motor(tgt[0] + tgt[1] * (c.s.cycles - tgt[2]) / CPU_HZ)
        ang = p.motor_abs
        if self.prev is not None: self.w = math.radians(ang - self.prev) / dt * self.P     # electrical rad/s
        self.prev = ang
        if not (p.port.get(3, 0) >> 2) & 1:
            self.id = self.iq = 0.0; self.iabc = (0.0, 0.0, 0.0); self.torque = 0.0; return
        vdc = c.read(GP - 0x618, 2) * 0.1 or 12.0
        d = self.duties()
        # inverter dead time (FACT TS0DTC0W = 0x50 = 80 PCLK = 1 us of 62.5 us): the phase voltage loses Td/T of Vdc
        # in the direction of its current; smoothed near zero current by the ripple (I0, STANDIN)
        dt_frac = (self.p._load(0xFFFFCC6C, 4) & 0xFFFF or 80) / 5000.0
        d = [x - dt_frac * math.tanh(i / self.I0) for x, i in zip(d, self.iabc)]
        m = sum(d) / 3.0
        vu, vv, vw = ((x - m) * vdc for x in d)
        th = self.theta_e()
        # Clarke/Park (amplitude-invariant)
        va = (2 * vu - vv - vw) / 3.0; vb = (vv - vw) / math.sqrt(3)
        cs, sn = math.cos(th), math.sin(th)
        vd = va * cs + vb * sn; vq = -va * sn + vb * cs
        h = dt / self.SUB
        for _ in range(self.SUB):
            did = (vd - self.R * self.id + self.w * self.LQ * self.iq) / self.LD
            diq = (vq - self.R * self.iq - self.w * (self.LD * self.id + self.PSI)) / self.LQ
            self.id += did * h; self.iq += diq * h
        ia = self.id * cs - self.iq * sn; ib = self.id * sn + self.iq * cs
        iu = ia; iv = -ia / 2 + ib * math.sqrt(3) / 2; iw = -ia / 2 - ib * math.sqrt(3) / 2
        self.iabc = (iu, iv, iw)
        self.torque = 1.5 * self.P * (self.PSI * self.iq + (self.LD - self.LQ) * self.id * self.iq)
    def raw12(self, n):
        c = self.p.c; sel = c.read(GP - 0x4E56, 1) & 3
        # two conversions per 2 kHz cycle (FACT): gp-0x4E6E = 0 -> FUN_699EA phase-current sample; gp-0x4E6E = 1
        # (armed by FUN_61820 with a different TS0CTL5 trigger) -> FUN_69CFC offset tracker (gp-0x5094.., checked by
        # FUN_6A808 -> event 44 / KFC_MOTOR_MON). STANDIN: low-side shunt sensing, so the offset sample sees 0 A.
        zero = c.read(GP - 0x4E6E, 1) == 1
        if n == 0: i, off, g = self.iabc[0], c.read(GP - 0x508C + 2 * sel, 2), c.read(GP - 0x4E3C + 4 * sel, 4)
        else: i, off, g = self.iabc[2 if self.order == "W" else 1], c.read(GP - 0x5084 + 2 * sel, 2), c.read(GP - 0x4E2C + 4 * sel, 4)
        g = struct.unpack("<f", struct.pack("<I", g))[0] or 0.016
        if not 1000 < off < 3100: off = 2048
        if zero: i = 0.0
        return max(0, min(4095, int(round(off - i / g))))


def make():
    c = v850.CPU(strict=True); c.set_xbanks(True)
    c.add_region(0, image(), readonly=True)
    raw = open(data_path(), "rb").read()
    c.add_region(DF_BASE, detag(raw), readonly=True)
    # STANDIN df_tag_window: boot reads DF_BASE+0x100000+off for every data word it checks (0x2244 -> 0x20D4)
    c.add_region(DF_BASE + 0x100000, tags(raw), readonly=True)
    ram = c.add_region(RAM_LO, b"", size=RAM_HI - RAM_LO)
    # STANDIN cal_overlay: app init 0x146DC unlocks 0xFA0012C4=1, copies flash 0xC6000/0xF8000 (4 KB each) to
    # 0xFA800000/0xFA801000, sets FA001300=0xC6000 / FA001304=0xF8000, locks. Modelled as plain RAM + registers; the
    # remap itself is NOT applied (identical while nobody writes the copy; writes are counted, see OVL_WATCH).
    c.add_region(0xFA800000, b"", size=0x2000)
    c.add_region(0xFA000000, b"", size=0x2000)
    p = Periph(c); c.set_periph(p)
    p.dfc = DFC(p)
    p.intc = INTC(p)
    p.taua = [TAUA(p, 0, 0xFFFFC400, 0xFF808200, 54), TAUA(p, 1, 0xFFFFC800, 0xFF809200, 70)]
    p.tsg = [TSG2(p, 0xFFFFCC00, 143, 142, adc_irq=88), TSG2(p, 0xFFFFD000, 160, 159)]
    p.ostm = [OSTM(p, 0xFFFFC000, 0xFF800020, 44), OSTM(p, 0xFFFFC100, 0xFF800040, 45)]
    p.pic = PIC(p)
    p.asic = ASIC(p)
    p.gatefb = GateFeedback(p)
    # FACT (Px4 manual 6.5.1): OPBT0 = FFFFFFEA for uPD70F3508 at HEAPCLK 160 / PCLK 80 MHz (FlexRay on); the app
    # picks the torque-capture scale from it (FUN_6195E: bits1:0 == 2, bits4:3 == 1 -> 10.24)
    p.rd[0xFF47000C] = lambda a, n: 0xFFFFFFEA
    # STANDIN bist: BIST.BSEQ0STRHBT (0xFF83B008) = 0x000000FF = all hardware BIST sequences passed; FUN_5C93A flags
    # event 22 when (~reg & 0xFF) | (reg & 0xFFFFFF00) != 0 (reset value 0 would mean every sequence failed)
    p.rd[0xFF83B008] = lambda a, n: 0x000000FF
    # STANDIN sga: self-test FUN_5CFCE expects SGAMESSTR1/SGACESSTR1 (0xFF83C00C/0xFF83D00C) bit31 = 1 after writes
    # to 0xFF83C004/0xFF83D004 and = 0 after writes to 0xFF83C000/0xFF83D000 (pseudo-error inject / clear sequence)
    sga = {"err": 0}
    def sga_set(v): sga["err"] = v; return False
    for a in (0xFF83C004, 0xFF83D004): p.wr[a] = lambda a, n, v: sga_set(1)
    for a in (0xFF83C000, 0xFF83D000): p.wr[a] = lambda a, n, v: sga_set(0)
    for a in (0xFF83C00C, 0xFF83D00C): p.rd[a] = lambda a, n: sga["err"] << 31
    # STANDIN pins: FUN_61CA0 needs pin ids 0xC,7,5,6 (table 0xBBE44: PPR3 b3, PPR7 b6, PPR3 b2, PPR3 b1) high
    PINS = {0xFFFF820C: 0x000E, 0xFFFF821C: 0x0040}
    for a, v in PINS.items(): p.rd[a] = (lambda v: lambda a, n: v)(v)
    # STANDIN steering index sensor on P7.0 (FACT: digital input #10 = PPR7 bit0 -> gp-0x4E68 (FUN_64xxx), edges
    # recorded with the multi-turn position gp-0x6CC4 (320 counts per steering deg) into four lists, centre learned
    # by FUN_3F32C / FUN_3D274: window width gp-0x35F8 must be 2895..5790 (9-18 deg), edge mismatch gp-0x35F6
    # <= 887 (2.8 deg); without edges gp-0x6772 stays 2 -> gp-0x67FE 0 -> stock LKAS never enabled).
    # Model: on while |true steering angle| < IDX_HALF (6 deg, OPEN) with IDX_HYST hysteresis; polarity TVA_IDXPOL.
    p.steer_abs = 0.0; p.idx_state = 0
    IDX_HALF, IDX_HYST = float(os.environ.get("TVA_IDXHALF", "6.0")), 0.3
    pol = os.environ.get("TVA_IDXPOL", "1") == "1"
    def ppr7(a, n):
        a_ = abs(p.steer_abs)
        if p.idx_state and a_ > IDX_HALF + IDX_HYST: p.idx_state = 0
        elif not p.idx_state and a_ < IDX_HALF - IDX_HYST: p.idx_state = 1
        b = p.idx_state if pol else 1 - p.idx_state
        return 0x0040 | b
    p.rd[0xFFFF821C] = ppr7
    # ports: PSRn (0xFFFF8100 + 4n) set/reset writes (upper half = mask, lower = level) update Pn (0xFFFF8000 + 4n)
    p.port = {}
    def psr(n):
        def w(a, k, v):
            m = (v >> 16) & 0xFFFF; cur = p.port.get(n, 0); cur = (cur & ~m) | (v & m)
            p.port[n] = cur; p._store(0xFFFF8000 + 4 * n, 2, cur)
            if n == 1: p.gatefb.p1 = cur
            return False
        return w
    for n in range(16): p.wr[0xFFFF8100 + 4 * n] = psr(n)
    p.inverter = Inverter(p)
    # STANDIN adc: ADCA0 CnCR (0xFFFFDC40 + 4n) results in bits 11:2 (app reads (v & 0xFFC) >> 2 = 10 bit).
    # Index n = (addr - 0xFFFFDC40) / 4 (the SVD names these C(n+1)CR). n10 = battery: gp-0x618 = (a*83 + 128) >> 8
    # [0.1 V], filtered -> gp-0x4F08, must be in [tp+0x5980, tp+0x597E] = 11.0..12.9 V (FUN_65A14 bit0 -> event 33
    # code 2) -> 12.0 V = 370. n11/n12 = NTC temperatures (gp-0x2E54 / gp-0x2E50, tables tp+0x5A72.. / tp+0x5A1A..)
    # -> 860 (~room temp, OPEN offset). n18 -> gp-0x4F1C (FUN_64202). Others mid-scale 512 (OPEN meaning).
    # (Sessions 1-5 had these one index too high: battery read 16.6 V.)
    # Real-unit levels (RAM dumps of a running controller):
    # battery gp-0x618 = 120 (12.0 V), NTC n11 -> gp-0x4EA0 = 586/563, n12 -> gp-0x2ACE = 637, n17 -> gp-0x4F0E = 767
    # (= raw 369 x 0x2154/4096). Currents n0/n1 stay mid-scale: the real zero offset depends on the active gain slot
    # gp-0x4E56 (per-slot 12-bit offsets in the dump), so one fixed level cannot match all slots; 470/477
    # (slot 3 only) failed the start-up offset check (event 3 code 0x111 at 0x6ABC6). A current model must apply
    # the per-slot offset.
    p.adc = {n: 512 for n in range(24)}; p.adc.update({10: 370, 11: 586, 12: 637, 17: 369})
    # deterministic +-2 LSB noise: the app fails stuck-value checks (FUN_63EE8: same C14 value 3x -> event 1)
    import random
    rng = random.Random(12345)
    last = {}
    # STANDIN analog dual sin/cos sensor on C2..C5 (FACT: ADC group-1 ISR FUN_6404C reads C2/C3/C4/C5 via gp-0x2E78/74/
    # 70/6C -> gp-0x4F26/2A/28/2C; FUN_63818 -> gp-0x4EFE/0x4F02 (pair A) and 0x4F00/0x4F04 (pair B), 10 bit;
    # FUN_65EDA: radius |(x-0x1FF, y-0x1FF)| -> gp-0x5000/0x4FFE, checked against tp+0x5970 = 345 +- tp+0x597A = 100
    # (FUN_668A4 -> event 4 codes 1/2 low, 4/8 high). Which pair is which shaft and sin vs cos: OPEN (likely the
    # torque/angle sensor, torque = angle difference across the torsion bar). Angles in radians: p.tas['a'], ['b'].
    p.tas = {"a": 0.0, "b": 0.0, "r": 345.0, "c": 511.0}
    import math
    def tas_val(n):
        th = p.tas["a"] if n in (2, 3) else p.tas["b"]
        return p.tas["c"] + p.tas["r"] * (math.sin(th) if n in (2, 4) else math.cos(th))
    # STANDIN analog quadrature sensor on C19/C21 (FACT: ISR FUN_6404C -> FUN_6428E reads C19 -> gp-0x4F14, C21 ->
    # gp-0x4F12; FUN_69272 normalises each with its factory cal record in code flash (C19: 0x11B0, C21: 0x11D0;
    # +0xE offset counts, +0x10 amplitude counts, +6 phase *0.003068 rad, +0xA/+0x14 3rd-harmonic phase/amplitude vs
    # the motor angle gp-0x4EEC) -> gp-0x4FE4/0x4FEC, magnitude gp-0x4FF4 must stay in [0.629, 1.597] (FUN_69606,
    # event 4 codes 0x100/0x200). Phases from the cal: C21 leads C19 by ~90 deg. 3rd-harmonic term not generated
    # (residual <= 17 counts). Angle p.quad (rad); meaning OPEN.
    img_ = open(code_path(), "rb").read()
    cal = {n: struct.unpack_from("<12H", img_, a) for n, a in ((19, 0x11B0), (21, 0x11D0))}
    p.quad = 0.0
    def quad_val(n):
        off, amp, ph = cal[n][7], cal[n][8], cal[n][3] * 0.003067962
        return off + amp * math.cos(p.quad - ph)
    # motor angle -> sensor angles (FACT-fit by sweeping the model and reading the app, scratch sweep.py):
    #   pairs C2/C3 + C4/C5 (AMR, 2x per turn): app motor angle gp-0x4ECE (12 bit/rev) = 258 - 2048/360 * phi_deg
    #   quad C19/C21 (1x per turn): app angle gp-0x4ED0 = 29 - 4096/360 * psi_deg
    # -> phi = 45.35 deg - 2*theta, psi = 2.55 deg - theta puts gp-0x4ECE = gp-0x4ED0 = theta * 4096/360.
    def set_motor(theta_deg):
        p.motor_deg = theta_deg % 360.0; p.motor_abs = theta_deg
        p.tas["a"] = p.tas["b"] = math.radians(45.35 - 2.0 * theta_deg)
        p.quad = math.radians(2.55 - theta_deg)
    p.set_motor = set_motor; set_motor(0.0)
    p.motor = MotorElectrical(p) if os.environ.get("TVA_MOTOR", "0") == "1" else None
    def adc_read(n):
        if n in (0, 1) and p.motor is not None and p.motor.prev is not None:
            return p.motor.raw12(n) & 0xFFC | (rng.randint(0, 3))
        base = int(round(tas_val(n))) if 2 <= n <= 5 else int(round(quad_val(n))) if n in cal else p.adc[n]
        v = max(0, min(1023, base + rng.randint(-2, 2)))
        if v == last.get(n): v = v + 1 if v < 1023 else v - 1      # never the same value twice in a row
        last[n] = v; return v << 2
    for n in range(24): p.rd[0xFFFFDC40 + 4 * n] = (lambda n: lambda a, k: adc_read(n))(n)
    p.dcra = [DCRA(p, 0xFFFFFA00, 0xFF836000), DCRA(p, 0xFFFFFB00, 0xFF837000)]
    p.fcn0 = TVAFCN(p, 0xFF480000, "FCN0")     # same Renesas FCN module as the Pilot model (../fcn.py)
    p.rps = RotorSensors(p); p.rps.start(0)
    p.timers = list(p.taua) + p.tsg + p.ostm + [p.rps]
    if p.motor is not None: p.motor.start(0); p.timers.append(p.motor)
    p.standins = standin_hooks(c)
    c.s.pc = 0
    return c, p, ram


ASIC_SELFTEST_EVENTS = (14, 15, 16, 17)
def standin_hooks(c):
    """STANDIN hooks (env TVA_FORCE=0 disables):
    asic_selftest: debounce reports FUN_5AFBA / FUN_5B68C (event r6, code r7, state r8) for the ASIC startup tests (events 14-17:
      FUN_5F106 / FUN_60154 / FUN_60DBE / FUN_62DB8, all driven by the CSIH0 chip whose register map is unknown)
      with state 2 (pre-failed) or 3 (failed) is turned into 0 (passed).
    (DTC memory: use replay.start(clear=True), which sends UDS 10 03 + 14 FFFFFF before the route traffic starts,
    as a technician's clear with the engine off; with traffic present the EPS answers 7F 14 22.)"""
    if os.environ.get("TVA_FORCE", "1") != "1": return {}
    st = {"first": True}
    def asic(cpu):
        if (cpu.s.r[6] & 0xFF) in ASIC_SELFTEST_EVENTS and (cpu.s.r[8] & 0xFF) in (2, 3): cpu.s.r[8] = 0
    # power-stage BIST: the sequencer FUN_6E6C8 (step gp-0x4E49) runs tests from table tp-0x2488 indexed by gp-0x28C3.
    # Tests 0-3 pass on the models (gate walk via CSIH1 feedback, phase-voltage captures); tests 4-10 need the relay /
    # charge-pump / DC-link analog behaviour (ADC C19 -> gp-0x4F1C, P3.3, P7.6), not modelled -> STANDIN: when the
    # sequencer reaches test 4, jump to step 3 (output enable), as if the remaining power-stage tests passed.
    def pwr_skip(cpu):
        if cpu.read(GP - 0x4E49, 1) == 2 and cpu.read(GP - 0x28C3, 1) >= 4:
            cpu.write(GP - 0x4E49, 1, 3); cpu.write(GP - 0x28CC, 2, 0)
    # NV writes: the boot EEPROM-emulation library drops itself to read-only level 1 at ~35 ms (FUN_3972 -> FUN_28B2,
    # a background pool job ends in error on the data-flash model), after which its write API (boot table 0x2050 ->
    # FUN_5BAA) rejects every write (code 0x23) and NvM block jobs end NOT_OK (block 9 write at ~0.53 s blocks the
    # EPS state 3 -> 4 via FUN_22078). STANDIN eel_write_ok: the write API returns 0 (accepted) without writing;
    # NV data is not persisted (irrelevant within one emulation run).
    def eel_write_ok(cpu):
        cpu.s.r[10] = 0; cpu.s.pc = cpu.s.r[31]
    # the same result is reported to a redundant second channel FUN_5B68C(event, code, state); both must agree
    # (a mismatch is flagged by the cross-check FUN_5B82A as KFC_INDEX)
    # STANDIN neutral_valid (TVA_NEUTRAL=0 disables): the steering neutral is kept in EEPROM (data-flash NV block,
    # RAM mirror gp+0x6464.. restored at ~8 ms, flag
    # byte gp+0x646C). A dump with the flag byte = 0 (never calibrated on a car / cleared), so the boot (FUN_3D4A2)
    # drops it (FUN_3BC48(0,0,0) invalidates, gp-0x6772 = 2, relearn from the P7.0 index at < 3 deg/s, which takes
    # 15-30 min of real driving) and stock LKAS stays off (needs gp-0x6772 == 5 -> gp-0x67FE == 2). A car with a
    # learned neutral restores it: flag bit0 (valid) -> state 1, bit 0x20 (confirmed, FUN_3D1F8 returns 2) ->
    # state 5. Stand-in: set the flag byte to 0x21 once, after the NV restore and before the boot decision.
    nst = {"done": False}
    def neutral_valid(cpu):
        if not nst["done"] and cpu.s.cycles > 0.01 * CPU_HZ:
            cpu.write(GP + 0x646C, 1, cpu.read(GP + 0x646C, 1) | 0x21); nst["done"] = True
    hooks = {0x5AFBA: asic, 0x5B68C: asic, 0x6E6C8: pwr_skip, 0x5BAA: eel_write_ok}
    if os.environ.get("TVA_NEUTRAL", "1") == "1": hooks[0x3D4A2] = neutral_valid
    return hooks


def run(c, maxs, p=None, chunk=200000, hooks=None):
    """event-driven: run to the next timer event, update timers, arbitrate the INTC, repeat"""
    hist = collections.Counter(); start = c.s.steps
    fns = collections.defaultdict(list)
    for src in ((getattr(p, "standins", {}) if p else {}), hooks or {}):
        for a, f in src.items(): fns[a].append(f)
    hooks = {a: (lambda L: lambda cpu: [f(cpu) for f in L])(L) for a, L in fns.items()}
    c.set_stops(list(hooks))
    if p: c.set_irq_stop(True)
    while c.s.steps - start < maxs:
        if p:
            now = c.s.cycles
            for t in p.timers: t.update(now)
            p.intc.offer()
            ev = [e for e in (t.next_event() for t in p.timers) if e is not None]
            c.set_cycle_limit(int(min(ev)) + 1 if ev else 0)
        if c.s.pc in hooks:            # the core never stops on a run's FIRST instruction: a chunk that ended on a hook PC
            hooks[c.s.pc](c); c.step(); continue   # (cycle limit / irq / eiret) would skip the hook -> fire it here
        st = c.run(chunk); hist[c.s.pc & ~0xFF] += 1
        if st == 11 and p: p.intc.accepted(); continue
        if st == 14: continue
        if st == 1 and c.s.pc in hooks: hooks[c.s.pc](c); c.step(); continue
        if st not in (2, 12): return st, hist
    return 2, hist


if __name__ == "__main__":
    maxs = int(float(sys.argv[1])) if len(sys.argv) > 1 else 5e6
    c, p, ram = make()
    st, hist = run(c, maxs, p)
    s = c.s
    print("status:", c.status_str(), "pc %08x steps %d cycles %d fault_pc %08x addr %08x op %08x" %
          (s.pc, s.steps, s.cycles, s.fault_pc, s.fault_addr, s.last_op))
    print("sp %08x gp %08x tp %08x lp %08x psw %08x" % (s.r[3], s.r[4], s.r[5], s.r[31], c.psw))
    print("hot:", [("%08x" % a, n) for a, n in hist.most_common(8)])
    print("periph regs touched:", len({(a) for a, n, w, pc in p.log}), " emulated %.3f s" % (s.cycles / CPU_HZ))
    print("interrupts:", {"%d %s" % (n, EIINT.get(n, "?")): k for n, k in p.intc.count.most_common(12)})
    print(p.report(int(os.environ.get("TVA_REP", "80"))))
