"""V850E2/Fx4 (Pilot TG7 / Ridgeline T6Z EPS) peripheral model — M2, built up from the firmware's own accesses.

The exact part is the original V850E2/Fx4 family (µPD70F40xx); Renesas does not publish its hardware manual, and
its system/clock/protection map differs from Fx4-L (PROTCMD here is 0xFF420014, not 0xFF420300). Modules shared
with Fx4-L sit at the same addresses (FCN0 0xFF480000, WDTA0 0xFF806000). So every register starts as plain
write-back storage, every access is logged with its PC, and behaviour is added only where the code depends on it.

Every behaviour that is not proven from code or manual is a STAND-IN and is listed in STANDINS (printed by boot.py).
"""
import collections, os

INFERENCES = {
    "timer_ffffc000": "0xFFFFC000/0xFFFFC100 = OS-timer-like, +0 CMP, +0x18 start, interval -> IC44.RF, clock = CPU clock",
    "intc_layout": "INTC IC/IMR registers as Fx4-L chapter 4 (0xFFFF6000+2n / 0xFFFF6400+2m)",
    "taub0": "TAUB0 split bases 0xFFFFC400 (CDR/TS/TT...) + 0xFF808000 (CMOR/TPS); ch m -> INTC 54+m; clock = CPU clock",
    "crc_unit": "0xFFFFFA00/0xFFFFFB00 CRC units: write +4 = seed, write +0 = 16-bit data, read +4 = result. CRC-16/"
                "CCITT-FALSE (poly 0x1021, no reflection, no xorout), data value fed MSB first: identified by matching all "
                "23 EEPROM blocks in the car snapshot (stored CRC = last halfword).",
    "dma": "DMA ch n at 0xFFFF7310+0x30n: +4 src, +0x14 dst (29-bit, bit28 -> 0xExxxxxxx), +0x22 count, +0x28 ctrl, +0x2A "
           "bit0 enable / bit1 request; trigger factor 0xFFFF7B00+2n (bit15 on). ctrl bits 5:4 src / 7:6 dst = 00 fixed, "
           "10 increment, 01 decrement (consistent for all 4 channels: SPI RX->RAM, RAM->SPI TX, duties RAM->PWM checked "
           "by 0x4279A); unit 4 bytes if ctrl bit14 else 1. Transfers are instantaneous.",
    "sync_start": "0xFFFFDB00 block = simultaneous timer start: DB00 bit0 enable, DB10 = TAUB0 channel mask, DB18 bits 3:0 = "
                  "TAUJ0 channel mask, write 1 to DB04 = start. Evidence: no software TS write exists for TAUJ0 ch0 or any "
                  "TAUB0 channel (TS helpers 0x430CA ch1 only / 0x42B00 uncalled, CTBP = 0), 0x520CC builds DB10/DB18 from "
                  "the timer config tables (enabled entries -> 0x303F / TAUJ0 ch0), 0x45210 writes DB04 = 1 right after "
                  "programming the periods; car RAM shows the TAUJ0 ch0 tick running and no fault 112 (TAUB0 2/3/12/13 run).",
    "taub_slave": "TAUB0 slave channels (CMOR MAS=0, STS=100 'start by master', e.g. 0x409) raise their INTC flag each time "
                  "their master (next lower channel with MAS=1, e.g. 0x801) expires; duty timing within the period ignored.",
    "fcu_program": "data-flash programming from the library's command stream (trace 11-18): FSADDR 0xFF434808 / FEADDR "
                   "0xFF43480C = data-flash offsets; commands to 0xFF6B0000: 0x50 clear status, 0xE8 n d1..dn 0xD0D0 = "
                   "program n halfwords at FSADDR (bits can only clear), 0x20 0xD0D0 = erase [FSADDR, FEADDR) to 0xFF; "
                   "other commands are consumed up to 0xD0D0 and ignored. Instant, never fails.",
    "pwm_unit": "0xFFFFCC00 block = motor PWM timer (app init 0x43366: period CC58 = 4000 = car gp-0x7D8C, dead time "
                "CC6C/CC70 = 120 = car gp-0x7D88/84; self-check 0x435E4 = fault 113). Modelled: CC34 bit0 = start; CC10 "
                "read bit0 = running, bit2 = count direction; CC28/CC2C = carrier counters (cycles mod period while "
                "running). Outputs, dead time and ADC triggering not modelled.",
    "tauj0": "TAUJ0 split bases 0xFFFFC200 (CDRm +4m, TE +0x50, TS +0x54, TT +0x58, RDT +0x68) + 0xFF811080 (CMORm +4m, "
             "TPS +0x10) = Fx4-L TAUJ offsets; ch m -> INTC 46+m (app driver 0x43280/0x4310A index IC 0xFFFF605C+2m and "
             "pair clear(1) with start ch1); count clock = TAUJ_HZ (OPEN: 80 MHz assumed like TAUB; firmware converts "
             "periods with 32000/unit; calibrate from CAN TX rates in M3)",
}

STANDINS = {
    "seed_variant_key": "Pilot only: data flash not dumped -> boot.seed_hooks writes the EEPROM variant key from the RAM "
                        "snapshot (gp-0x632C) at FUN_359F8. Result matches the car: record 10, variant 3, LKAS row 0x202AE, "
                        "status row 0x2C2A8. Other EEPROM-derived values (learned table 0xFEDFD200..) are NOT seeded yet.",
    "irq87_source": "INTC 87 (control ISR 0x5F980 -> 0x454B0: ADC read, control law 0x2D15E) hardware source not modelled "
                    "(ADC/DMA chain). Car RAM: background count gp-0x7B78 (193 runs, triggered every 4th 87 pass by "
                    "0x45752) = 412,687 and tick count = 1,650,752 = 4.0000 x -> f87 == f46. Stand-in: raise 87 once per "
                    "TAUJ0 ch0 period, half a period after each ch0 tick.",
    "adc_snapshot": "ADC result registers 0xFFFFDC40+4n (n 0..17) return the car RAM snapshot's raw values (key on, standstill, "
                    "11.6 V): normal scans (0xFFFFDCDC == 0) from the slots the app copies them to (pointer table "
                    "0x12A1C, e.g. ch0 -> gp-0x7B64), self-diagnostic scans (DCDC != 0, scan cfg 4) from table 0x12A64 "
                    "(car: 21888/32816/43760 reference pattern). Angle-sensor ch3/ch5 return the car's calibrated centre "
                    "(gp-0x7C7C/78 = 32656/32739) until the app's centre calibration completes (gp-0x7D6C = 2), then the "
                    "car's live sin/cos (fixed rotor angle ~15.5 deg). ch13 (supply after the power relay) = car value "
                    "while the relay output gp-0x660E is on, else 0. Values are constant (no noise, no dynamics). Diagnostic "
                    "scans (0xFF81D11C/D120 or DCDC set) return the car's per-level reference values rotated per the "
                    "app's pattern table tp+0x16BC (DCDC=5: ch0 low/mid/high as in the car; DCDC=0: shifted by one); "
                    "0xFFFFDC9C = 0xFFC0 in DCDC mode (car), 0x0040 otherwise (mirror, assumed).",
    "df_config_window": "boot flash library 0x2BCC runs a stack routine: 0xFF434818 = 0x3B80 (config window), reads halfwords "
                        "at data flash +0x50/+0x88, restores 0x3B00; low byte = clock divider r, FCU MHz = ceil(80/r) must "
                        "be 8..80 and r == 2 is special-cased. Silicon values unknown -> return 2 (40 MHz) in that window.",
    "fcu_ready": "flash command unit status 0xFF434600 (FSTATR-like, boot 0x28F4 polls bit 15) reads 0x8000 = ready, no "
                 "error bits: every FCU command completes at once and succeeds.",
    "seed_dataflash": "Pilot only: data flash not dumped -> boot.seed_dataflash rebuilds the 23 EEPROM items (table tp+0x2F30, "
                      "areas tp+0x2EDC, bank gp-0x5A3C = 0 from the snapshot) from the RAM snapshot copies into primary "
                      "and backup slots. The snapshot blocks' CRCs verify 23/23 with the modelled CRC unit, so this is "
                      "the loaded content, not invented data. The rest of data flash stays erased.",
    "dma_hw_trigger": "DMA hardware trigger factor 0x14 (ch0, which then starts ch1 = PWM duty load) fires right before each "
                      "interrupt-87 event (PWM/ADC source not modelled). SPI-triggered channels (0x4C/0x4D) never fire.",
    "port_inputs": "pin-read registers 0xFFFF8200 (port 0) bits 2,3 and 0xFFFF8214 (port 5) bit 2 read 1 (tested by shr+carry) (power-stage ready "
                   "inputs, debounced into gp-0x6167/6166/6163; the app latches gp-0x6162 when all three are 1 - car "
                   "snapshot has gp-0x6162 = 1) until 8 rising edges of the P5.0 kick have been echoed, then 0 (car snapshot: "
                   "copies 0; step 6 of the power-up sequencer 0x4AB24 requires them low after gp-0x6161 = 1, fault 36). "
                   "External watchdog/enable behaviour INFERRED; the edge count is arbitrary within the debounce.",
    "wd_echo": "P5.0 (toggled at 1 kHz through PSR5 0xFFFF8114 by 0x52AD8 once gp-0x6162 = 1) is echoed as INTC 19 on every "
               "0->1 edge (ISR 19 -> 0x52AEA counts gp-0x65FF; 0x534A8 needs 3..5 per 8 ms = 4 edges of a 500 Hz square "
               "wave -> gp-0x6161). External IC/wiring INFERRED from that arithmetic.",
    "spi_supervisor": "CSIH (0xFFFFEA00) peer = supervisor chip. Master frame (0x52A7A/0x529EE): byte0 = seq<<4 | state<<1 "
                      "written to TX 0xFFFFEA38 (bit16 set), 4 more bytes by DMA ch3, 5 reply bytes by DMA ch2 into "
                      "gp-0x6640. Reply (checked by 0x528BE): [rseq<<4 | flags, d1, d2, d3, ~sum] with rseq = seq-1. Car "
                      "snapshot: last reply c0 59 00 00 e6, d1 history per rseq = 'HN62203SR013Y29A' (gp-0x6660), flags 0. "
                      "Model: instant transaction on the first-byte write; reply rseq = seq-1, d1 = that ID char, d2 = d3 "
                      "= 0; flag bit1 = MCU error-output pin (ECM, see ecm_errout), flag bits 3/2 = its own disable-line states "
                      "(cross-checked against port 0 bits 3/2 by 0x4CA82, fault 65), bit0 = 0. Master byte1 bit6 "
                      "(gp-0x6115, power-up steps 0x17..0x1A) = shutdown request: the supervisor then drives port 0 bits "
                      "2/3 high (-> gp-0x6164/6165) and disables the pre-driver (phases undriven).",
    "ecm_errout": "ECM 0xFF83C000/0xFF83D000: after the 0xA5 protection write (+0x10), writing 1 to +0x000 asserts the error "
                  "output pin (0x52730, driven by gp-0x613A via gp-0x6604), writing 1 to +0x004 clears it (0x52492). Power-up "
                  "step 8 (0x4AC5E) asserts it and expects the supervisor's flag bit1 (gp-0x60F7) = 1.",
    "inverter": "motor phase voltages (ADC ch15/16/17 -> gp-0x7B1E/1C/1A mV): forced-FET register 0xFFFFCC00 (written by "
                 "0x4350C; codes from the power-up matrix: bit1 U-high 0x4000, bit2 U-low 0x2000, bit3 V-high 0x1000, "
                 "bit4 V-low 0x400, bit5 W-high 0x200, bit6 W-low 0x100) with the pre-driver supply P1.9 on: forced "
                 "high = battery, forced low = 0, undriven phases = mean of the driven ones (star windings) only while the "
                 "motor phase relay (TAUB0 ch5 duty, gp-0x660C) is closed, else bias; PWM mode "
                 "(0xFF82E200 = 0x7E) = car snapshot phase values; pre-driver off or nothing driven = bias 0.33 x battery.",
    "current_sense": "ADC ch6 = motor current sense (gp-0x7CA2 = (raw-9867)*0.656; car at rest 527). Power-up step 0x2D "
                     "(0x4A45A, fault 32) applies unbalanced duties and needs >= 2000. Stand-in: with relay closed, "
                     "pre-driver on and PWM enabled and only during the power-up self-test (gp-0x7A87 = 0), raw = car "
                     "value + 100000 x (max-min duty)/period; in assist it reads the car's zero-current value (otherwise "
                     "assist duties trip overcurrent fault 87). Phase currents ch0-2: see motor_plant. NOT physical "
                     "(placeholder).",
    "motor_plant": "boot.MotorPlant (V850_PLANT=ideal, default): ideal current loop - phase currents ADC ch0/1/2 follow the "
                   "firmware's phase-current reference gp-0x4CA0/9E/9C (first-order lag 0.3 ms) while gp-0x4CF4 == 1 and "
                   "PWM is on; inverse of the 0x4465C/0x44712/0x447C8 scaling. Ignores duties: does not test the current "
                   "regulator. V850_PLANT=off restores zero current.",
    "fcu_selfcheck": "flash-library FCU check (boot 0x2A6A): after the 8 KB copy 0x6000->0xFF430000 the boot reads an end "
                     "pointer at 0xFF431FF8 and a sum at 0xFF431FFC. Silicon readback of that area is not what was written "
                     "(sum mismatch over every range) -> read 0xFF431FF8 = 0xFF430000 (empty), 0xFF431FFC = 0 (match).",
}


class Periph:
    def __init__(self, cpu, log_first=True):
        self.c = cpu; self._wpage = {}; self.windows = []
        self.ci = False                                       # INTC + timers in C (V850_CINTC, needs the C windows)
        if os.environ.get("V850_FASTMMIO", "1") == "1":       # register windows served in C (speed; see _install_windows)
            self.ci = os.environ.get("V850_CINTC", "0") == "1"    # default Python path until the C engine is bit-exact
            self._install_windows()
            if self.ci: self.c.ci_enable(self.TAUB_LO + 0x200, self.TAUB_IRQ0, self.TAUJ_IRQ0, self.IRQ87_HALF)
        self.regs = {}; self.pending = set(); self._hpage = {}; self._hn = -1; self._nx = None; self._nxok = False; self._tmaster = {}; self._in_update = False; self.first = collections.OrderedDict(); self.count = collections.Counter()
        self.handlers = []          # (lo, hi, fn(addr, size, is_write, value) -> value or None to fall through)
        self.log_first = log_first; self.trace = None
        self._irq_missed = collections.Counter(); self.irq_raised = {}; self._irq_lat = collections.defaultdict(lambda: [0, 0])
        self._irq_dur = collections.defaultdict(lambda: [0, 0, 0]); self.isr_open = []
        self.inservice = []; self.offered = None; self._eiret_seen = 0; self._irq_count = collections.Counter()
        self.periodic = {}          # STAND-IN interrupt sources: ch -> {"t0", "period", "k"} (see add_periodic)
        self.events = []            # one-shot raises: [(cycle, ch)]
        self.dma_count = collections.Counter(); self.spi_log = []; self.p5_edges = 0; self.ecm_err = 0; self.sup_disable = 0
        self.adc_normal = self.adc_diag = None; self.adc_hook = None    # set by boot.sensor_standins (STANDINS["adc_snapshot"])
        self._install(); self._install_intc(); self._install_timers(); self._install_taub(); self._install_tauj()

    # ---------------------------------------------------------------- framework
    def on(self, lo, hi=None):
        hi = lo + 1 if hi is None else hi
        def deco(fn): self.handlers.append((lo, hi, fn)); return fn
        return deco

    def __call__(self, a, n, w, v):
        if w: self._nxok = False                 # any register write may change timer state -> next-event cache stale
        k = (a, n, w)
        self.count[k] += 1
        if self.log_first and k not in self.first: self.first[k] = (self.c.s.pc, v if w else None)
        if self.trace is not None: self.trace.append((self.c.s.pc, a, n, w, v))
        if len(self.handlers) != self._hn: self._hpage = {}; self._hn = len(self.handlers)
        hs = self._hpage.get(a >> 8)
        if hs is None:
            pg = a >> 8 << 8; hs = self._hpage[a >> 8] = [h for h in self.handlers if h[0] < pg + 256 + 4 and h[1] > pg - 4]
        for lo, hi, fn in hs:
            if lo <= a < hi:
                r = fn(a, n, w, v)
                if r is not None: return r
        if w: self._store(a, n, v); return 0
        return self._load(a, n)

    # ---------------------------------------------------------------- C-served register windows (speed)
    # Plain-storage registers in these windows are read/written by the C core directly (no Python callback); only
    # bytes whose ACCESS START address has a behaviour handler are trapped back to __call__ (same dispatch, same
    # result). _load/_store use the same C buffer, so peripheral models see one register file. Accesses that are not
    # trapped do not appear in self.count/self.first/self.trace (set V850_FASTMMIO=0 for a complete access map).
    WINDOWS = [(0xFFFF7300, 0xFFFF7500), (0xFFFF7B00, 0xFFFF7C00), (0xFFFFCC00, 0xFFFFCD00), (0xFFFFDC00, 0xFFFFDD00),
               (0xFF81D100, 0xFF81D200)]
    TRAPS = [  # (lo, hi, mode) access START addresses: 1 read -> callback, 2 write -> callback,
               # 4 write handled in C: PWM duty bit 0 cleared on word-aligned writes (= _pwmduty),
               # 8 write handled in C: DMA DCTL, store then transfer when bits 1:0 = 3 (= _dma / dma_transfer)
        *[(0xFFFF7310 + 0x30 * ch + 0x2A, 0xFFFF7310 + 0x30 * ch + 0x2B, 8) for ch in range(8)],
        (0xFFFFCC10, 0xFFFFCC11, 3),        # PWM status (_pwmst)
        (0xFFFFCC28, 0xFFFFCC30, 1),        # PWM counters (_pwmcnt)
        (0xFFFFCCB0, 0xFFFFCCBC, 4),        # PWM duty
        (0xFFFFDC40, 0xFFFFDC88, 1),        # ADC results (_adc -> stand-ins / plant)
        (0xFFFFDC9C, 0xFFFFDC9E, 1),        # ADC diag (_adcdiag2)
    ]

    CI_WINDOWS = [(0xFFFF6000, 0xFFFF6500), (0xFF808000, 0xFF808300)]       # INTC IC/IMR, TAUB CMOR/TPS (C mode)
    CI_TRAPS = [(0xFFFF6000, 0xFFFF6200, 16), (0xFFFF6400, 0xFFFF6420, 32), (0xFF808200, 0xFF808240, 64)]

    def _install_windows(self):
        for lo, hi in self.WINDOWS + (self.CI_WINDOWS if self.ci else []):
            assert lo & 0xFF == 0 and hi & 0xFF == 0
            buf, trap = self.c.add_mmio(lo, hi - lo); self.windows.append((lo, hi, buf, trap))
            for pg in range(lo >> 8, hi >> 8): self._wpage[pg] = (lo, buf)
        self.c.set_dma(0xFFFF7310, 0x30)
        for tlo, thi, mode in self.TRAPS + (self.CI_TRAPS if self.ci else []):
            for lo, hi, buf, trap in self.windows:
                for a in range(max(lo, tlo), min(hi, thi)): trap[a - lo] |= mode

    def _store(self, a, n, v):
        w = self._wpage.get(a >> 8)
        if w is not None:
            b = w[1]; o = a - w[0]; b[o] = v & 0xFF
            if n > 1:
                b[o + 1] = (v >> 8) & 0xFF
                if n > 2: b[o + 2] = (v >> 16) & 0xFF; b[o + 3] = (v >> 24) & 0xFF
            return
        r = self.regs
        if 0xFF808200 <= a + n and a < 0xFF808240: self._tmaster.clear(); self._kick()   # TAUB CMOR (master bit cache)
        r[a] = v & 0xFF
        if n > 1:
            r[a + 1] = (v >> 8) & 0xFF
            if n > 2: r[a + 2] = (v >> 16) & 0xFF; r[a + 3] = (v >> 24) & 0xFF
        if 0xFFFF6000 <= a < 0xFFFF6200 or 0xFFFF6000 < a + n <= 0xFFFF6200:      # keep the RF-pending set exact
            for ch in {(x - 0xFFFF6000) >> 1 for x in range(a, a + n) if 0xFFFF6000 <= x < 0xFFFF6200}:
                if r.get(0xFFFF6001 + 2 * ch, 0) & 0x10: self.pending.add(ch)
                else: self.pending.discard(ch)

    def _load(self, a, n):
        w = self._wpage.get(a >> 8)
        if w is not None:
            b = w[1]; o = a - w[0]
            if n == 1: return b[o]
            if n == 2: return b[o] | (b[o + 1] << 8)
            return b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (b[o + 3] << 24)
        g = self.regs.get
        if n == 1: return g(a, 0)
        if n == 2: return g(a, 0) | (g(a + 1, 0) << 8)
        return g(a, 0) | (g(a + 1, 0) << 8) | (g(a + 2, 0) << 16) | (g(a + 3, 0) << 24)

    # ---------------------------------------------------------------- behaviour
    def _install(self):
        # Write-protection status: the boot's protected-write helper (0x14B2) writes 0xA5 to 0xFF420014, then
        # value/~value/value to the target, reads PROTS 0xFF420018 (must be 0) and the target back (= value).
        @self.on(0xFF420018)
        def _prots(a, n, w, v):
            return 0 if not w else None

        # Reset-cause register (boot FUN_18D4 reads 0xFF83B008, keeps it in retention regs 0xFF83F030.. and copies it to
        # fedfa830; app faults 3/5 check it). Power-on value 0x8877: FACT from the car snapshot (fedfa830 = 0x8877) and
        # the boot's own constant at 0x3F00 (= 0x8877).
        @self.on(0xFF83B008, 0xFF83B00C)
        def _resf(a, n, w, v):
            return (0x8877 >> (8 * (a - 0xFF83B008))) & ((1 << (8 * n)) - 1) if not w else None

        # CRC units (INFERENCES["crc_unit"])
        self.crc = {0xFFFFFA00: 0xFFFF, 0xFFFFFB00: 0xFFFF}
        @self.on(0xFFFFFA00, 0xFFFFFA08)
        def _crca(a, n, w, v): return self._crc(0xFFFFFA00, a, n, w, v)
        @self.on(0xFFFFFB00, 0xFFFFFB08)
        def _crcb(a, n, w, v): return self._crc(0xFFFFFB00, a, n, w, v)

        # DMA (INFERENCES["dma"])
        @self.on(0xFFFF7310, 0xFFFF7310 + 0x30 * 8)
        def _dma(a, n, w, v):
            ch, off = divmod(a - 0xFFFF7310, 0x30)
            if not w or off != 0x2A: return None
            self._store(a, n, v)
            if (v & 3) == 3: self.dma_transfer(ch)
            return 0

        PPR_HIGH = {0xFFFF8200: 0x000C, 0xFFFF8214: 0x0004}                 # STANDINS["port_inputs"]
        @self.on(0xFFFF8200, 0xFFFF8240)
        def _ppr(a, n, w, v):
            if w: return None
            hi = PPR_HIGH.get(a, 0) if self.p5_edges < 8 else 0
            if self.sup_disable and a == 0xFFFF8200: hi |= 0x000C               # supervisor disable lines
            return (self._load(a, n) | hi) & ((1 << (8 * n)) - 1)

        @self.on(0xFFFF8100, 0xFFFF8140)                  # PSRn: set/clear Pn bits (mask in upper half)
        def _psr(a, n, w, v):
            if not w or n != 4: return None
            pn = 0xFFFF8000 + (a - 0xFFFF8100)
            old = self._load(pn, 2); m = v >> 16
            new = (old & ~m) | (v & m)
            self._store(pn, 2, new); self._store(a, n, v)
            if a == 0xFFFF8114 and (new & 1) and not (old & 1): self.raise_irq(19); self.p5_edges += 1   # STANDINS["wd_echo"]
            return 0

        @self.on(0xFF83C000, 0xFF83C008)                  # STANDINS["ecm_errout"]
        def _ecm(a, n, w, v):
            if not w: return None
            self._store(a, n, v)
            if a == 0xFF83C000 and v & 1: self.ecm_err = 1
            if a == 0xFF83C004 and v & 1: self.ecm_err = 0; self.sup_disable = 0
            return 0

        @self.on(0xFFFFEA38, 0xFFFFEA3C)                  # STANDINS["spi_supervisor"]
        def _csitx(a, n, w, v):
            if not w or n != 4: return None
            self._store(a, n, v)
            if (v & 0x10000) and self._load(0xFFFF739A, 1) & 1 and self._load(0xFFFF73CA, 1) & 1:
                self.spi_transaction(v & 0xFF)
            return 0

        @self.on(0xFFFFCC10, 0xFFFFCC11)                  # INFERENCES["pwm_unit"]
        def _pwmst(a, n, w, v):
            if w: return None
            run = self._load(0xFFFFCC34, 1) & 1; per = max(1, self._load(0xFFFFCC58, 4))
            return run | (((self.c.s.cycles // per) & 1) << 2 if run else 0)

        @self.on(0xFFFFCCB0, 0xFFFFCCBC)                  # duty registers: bit 0 not implemented (0x4279A masks RAM & 0xFFFE)
        def _pwmduty(a, n, w, v):
            if not w: return None
            self._store(a, n, v & ~1 if (a & 3) == 0 else v); return 0

        @self.on(0xFFFFCC28, 0xFFFFCC30)
        def _pwmcnt(a, n, w, v):
            if w or not self._load(0xFFFFCC34, 1) & 1: return None
            return self.c.s.cycles % max(1, self._load(0xFFFFCC58, 4))

        @self.on(0xFFFFDB04, 0xFFFFDB05)                  # INFERENCES["sync_start"]
        def _sync(a, n, w, v):
            if not w: return None
            self._store(a, n, v)
            if v & 1: self.sync_start()
            return 0

        @self.on(0xFF434600, 0xFF434602)                  # STANDINS["fcu_ready"]
        def _fstatr(a, n, w, v):
            return 0x8000 if not w else None

        # Data-flash window select (boot 0x2E9C): car snapshot shows the library chose 0x02000000 -> a written 1 does
        # not read back. FACT from car RAM (fedfa8a8); register semantics INFERENCE.
        @self.on(0xFF77201C, 0xFF772020)
        def _dfsel(a, n, w, v):
            return 0 if not w else None

        # ADC results (STANDINS["adc_snapshot"])
        @self.on(0xFFFFDC40, 0xFFFFDC88)
        def _adc(a, n, w, v):
            if w or self.adc_normal is None: return None
            ch = (a - 0xFFFFDC40) // 4
            if (a & 3) != 0: return None
            if not self._adc_diag_mode():
                hv = self.adc_hook(ch) if self.adc_hook else None
                return self.adc_normal[ch] if hv is None else hv
            pat = (1, 2, 3) if self._load(0xFFFFDCDC, 4) else (2, 3, 1)      # app table tp+0x16BC (mode 2 / mode 1)
            return self.adc_level[pat[ch % 3]]

        @self.on(0xFFFFDC9C, 0xFFFFDC9E)
        def _adcdiag2(a, n, w, v):
            if w or self.adc_normal is None: return None
            return 0xFFC0 if self._load(0xFFFFDCDC, 4) else 0x0040      # car (mode 2) = 0xFFC0; mode 1 mirrored

        # FCU self-check stand-in (see STANDINS["fcu_selfcheck"])
        @self.on(0xFF431FF8, 0xFF432000)
        def _fcu(a, n, w, v):
            if w: return None
            if a == 0xFF431FF8: return 0xFF430000
            if a == 0xFF431FFC: return 0
            return None

    # ---------------------------------------------------------------- interrupt statistics (Python or C engine)
    def _cstats(self): return self.c.ci_stats()
    @property
    def irq_count(self):
        if not self.ci: return self._irq_count
        return collections.Counter({ch: r[0] for ch, r in enumerate(self._cstats()) if r[0]})
    @property
    def irq_missed(self):
        if not self.ci: return self._irq_missed
        return collections.Counter({ch: r[1] for ch, r in enumerate(self._cstats()) if r[1]})
    @property
    def irq_lat(self):
        if not self.ci: return self._irq_lat
        d = collections.defaultdict(lambda: [0, 0]); d.update({ch: [r[2], r[3]] for ch, r in enumerate(self._cstats()) if r[0]}); return d
    @property
    def irq_dur(self):
        if not self.ci: return self._irq_dur
        d = collections.defaultdict(lambda: [0, 0, 0]); d.update({ch: [r[4], r[5], r[6]] for ch, r in enumerate(self._cstats()) if r[6]}); return d

    def stats_clear(self):
        """reset missed/latency/duration statistics (not the accept counts)"""
        if self.ci: self.c.ci_stats_clear(False)
        else:
            for d in (self._irq_missed, self._irq_lat, self._irq_dur): d.clear()

    # ---------------------------------------------------------------- INTC (Fx4-L layout, chapter 4)
    # ICn 16-bit at 0xFFFF6000 + 2n: bit12 RF (request), bit7 MK (mask), bits2:0 priority; reset 0x008F.
    # IMRm at 0xFFFF6400 + 2m mirrors MK bits of channels 16m..16m+15.
    def ic(self, n):
        if self.ci: return self.c.ci_ic(n)
        a = 0xFFFF6000 + 2 * n
        if a not in self.regs: self._store(a, 2, 0x008F)
        return self._load(a, 2)

    def ic_set(self, n, v):
        if self.ci: self.c.ci_ic_set(n, v); return
        self._store(0xFFFF6000 + 2 * n, 2, v & 0xFFFF)

    def raise_irq(self, n):
        if self.ci: self.c.ci_raise(n); return             # C: stats + RF + arbitration
        v = self.ic(n)
        if not v & 0x80:                                   # stress stats, unmasked channels only (no behaviour change)
            if v & 0x1000: self._irq_missed[n] += 1         # previous request not yet serviced -> one is lost
            else: self.irq_raised[n] = self.c.s.cycles
        self.ic_set(n, v | 0x1000)
        if not self._in_update: self.irq_offer()           # a request raised by a register handler arbitrates now
                                                           # (hardware: next instruction boundary), not at the next stop

    def _install_intc(self):
        if self.ci: return                                 # IC/IMR writes are trapped in C (ci_icwrite / ci_imrwrite)
        @self.on(0xFFFF6000, 0xFFFF6200)
        def _ic(a, n, w, v):
            ch = (a - 0xFFFF6000) // 2; self.ic(ch); self.update(force=True)
            if not w: return None                          # stored value (lazy timers updated above)
            self._store(a, n, v)
            mk = (self.ic(ch) >> 7) & 1; m = 0xFFFF6400 + 2 * (ch // 16); bit = ch % 16
            self._store(m, 2, (self._load(m, 2) & ~(1 << bit)) | (mk << bit))
            self.irq_offer(); self._kick(); return 0                     # software request / unmask takes effect at once

        @self.on(0xFFFF6400, 0xFFFF6420)
        def _imr(a, n, w, v):
            if not w: return None
            self.update(force=True)
            self._store(a, n, v); base = (a - 0xFFFF6400) & ~1; word = self._load(0xFFFF6400 + base, 2)
            for bit in range(16):
                ch = (base // 2) * 16 + bit; cur = self.ic(ch)
                self.ic_set(ch, (cur & ~0x80) | (0x80 if (word >> bit) & 1 else 0))
            self.irq_offer(); self._kick(); return 0

    # ---------------------------------------------------------------- interrupt arbitration (E2S Table 6-1, Fx4-L 4.7)
    # Accept the highest-priority (P, then lowest n) channel with RF=1, MK=0 whose P beats every in-service level.
    # Entry: exception code 0x80+0x10n, handler 0x80+0x10n (vector table in the boot area), RF cleared, ISPR bit set.
    # EIRET (counted by the core) clears the most recent in-service level.
    ACCEPT_STOP = 11

    def _kick(self):
        """Python path: timer/mask state changed inside a run chunk -> stop the core after this instruction so
        boot.run recomputes next_event. Without it a timer started mid-chunk fired only at the chunk's old cycle
        limit (TAUJ0 start @5123624 -> first INT46 late by up to a chunk; base2 carried that artifact)."""
        if not self.ci and not self._in_update: self.c.set_cycle_limit(self.c.s.cycles)

    def irq_offer(self):
        if self.ci: return
        self._eiret_sync()
        best = None
        for ch in sorted(self.pending):
            v = self._load(0xFFFF6000 + 2 * ch, 2)
            if not (v & 0x1000) or (v & 0x80): continue
            pri = v & 7
            if self.inservice and pri >= min(self.inservice): continue
            if best is None or pri < best[0]: best = (pri, ch)
        if best is None:
            if self.offered is not None: self.c.irq_clear(); self.offered = None
            return
        if self.offered != best[1]:
            ch = best[1]; self.c.irq(0x80 + 0x10 * ch, 0x80 + 0x10 * ch); self.offered = ch

    def irq_accepted(self):
        if self.ci: return
        ch = self.offered; self.offered = None
        if ch is None: return
        self.ic_set(ch, self.ic(ch) & ~0x1000); self.inservice.append(self.ic(ch) & 7)
        self._irq_count[ch] += 1
        now = self.c.s.cycles; r0 = self.irq_raised.pop(ch, None)
        if r0 is not None:
            lat = now - r0; st = self._irq_lat[ch]; st[0] += lat; st[1] = max(st[1], lat)
        self.isr_open.append((ch, now))

    def _eiret_sync(self):
        n = self.c.s.eiret_n
        while self._eiret_seen < n:
            self._eiret_seen += 1
            if self.inservice: self.inservice.pop()
            if self.isr_open:                              # duration accept -> EIRET (incl. nested ISRs), exact cycle
                ch, t0 = self.isr_open.pop(); d = self.c.s.cycles - t0; st = self._irq_dur[ch]
                st[0] += d; st[1] = max(st[1], d); st[2] += 1

    # ---------------------------------------------------------------- 0xFFFFC000 timer (Fx4, undocumented)
    # Two instances at 0xFFFFC000 / 0xFFFFC100. Boot (0x1324..0x134A): CMP(+0)=80000, +8=0, +0xC=0, +0x14=0, +0x18=1,
    # then masks channel 44 (IMR2 bit 12 via byte 0xFFFF6405=0x10) and polls IC44.RF. INFERENCE: +0x18 = start
    # trigger, channel 44 = instance 0 interval interrupt, counter clock = CPU clock (80 MHz -> 1 ms at CMP 80000).
    TIMERS = {0xFFFFC000: 44, 0xFFFFC100: None}

    def _install_timers(self):
        self.tim = {b: {"run": False, "t0": 0, "cmp": 0} for b in self.TIMERS}

        @self.on(0xFFFFC000, 0xFFFFC200)
        def _t(a, n, w, v):
            base = a & ~0xFF; off = a & 0xFF; t = self.tim[base]
            if self.ci:
                i = (base - 0xFFFFC000) >> 8; irq = self.TIMERS[base]; irq = -1 if irq is None else irq
                if w:
                    self._store(a, n, v)
                    if off == 0x00: self.c.ci_tim(i, False, v, irq)
                    if off == 0x18 and (v & 1): self.c.ci_tim(i, True, self._load(base, 4), irq)
                    return 0
                on, t0, cmp = self.c.ci_state()[2][i]
                if off == 0x04 and on: return cmp - ((self.c.s.cycles - t0) % (cmp + 1))
                return None
            if w:
                self._store(a, n, v)
                if off == 0x00: t["cmp"] = v
                # restart = count from 0 again (k reset): the app's warm jump into the boot (0x8134 -> 0x131E/0x137A)
                # restarts this timer; keeping the old k silenced the loader's 1 ms tick for ~11 s (flash path, 11-24)
                if off == 0x18 and (v & 1): t.update(run=True, t0=self.c.s.cycles, cmp=self._load(base, 4), k=0)
                self._kick(); return 0
            if off == 0x04 and t["run"]:
                p = t["cmp"] + 1; return t["cmp"] - ((self.c.s.cycles - t["t0"]) % p)   # down-counter (assumed)
            return None

    # ---------------------------------------------------------------- TAUB0 (Fx4-L chapter 14 offsets, split bases)
    # This chip: CDRm/CNTm/CMURm/CSRm/TS/TT/TE/TO* at 0xFFFFC400 + Fx4-L offset; CMORm/TPS/RDx at 0xFF808000 + offset
    # (boot 0x4176..0x4204: CDR10=19999 @FFFFC428, CMOR10=0xC001 @FF808228, TPS=0x2FF0 @FF808240, TS=0x400 @FFFFC5C4,
    # then polls IC64.RF). INFERENCE: TAUB0 channel m -> INTC channel 54+m; interval mode period = (CDR+1)*prescale.
    TAUB_HI, TAUB_LO, TAUB_IRQ0 = 0xFFFFC400, 0xFF808000, 54

    def _install_taub(self):
        self.taub = {}          # m -> {t0, period, k}

        @self.on(self.TAUB_HI + 0x1C4, self.TAUB_HI + 0x1C6)                  # TS: start channels
        def _ts(a, n, w, v):
            if not w: return 0
            for m in range(16):
                if (v >> m) & 1: self._taub_start(m)
            self._store(self.TAUB_HI + 0x1C0, 2, self._load(self.TAUB_HI + 0x1C0, 2) | (v & 0xFFFF))   # TE
            return 0

        @self.on(self.TAUB_HI + 0x80, self.TAUB_HI + 0xC0)                    # CNTm: live down counter
        def _cnt(a, n, w, v):
            m = (a - self.TAUB_HI - 0x80) // 4
            if w or not self._taub_on(m): return None
            if self.ci: on, t0, per = self.c.ci_state()[0][m]
            else: t = self.taub[m]; t0, per = t["t0"], t["period"]
            return (per - 1 - (self.c.s.cycles - t0) % per) & 0xFFFF

        @self.on(self.TAUB_HI + 0x1C8, self.TAUB_HI + 0x1CA)                  # TT: stop channels
        def _tt(a, n, w, v):
            if not w: return 0
            for m in range(16):
                if (v >> m) & 1:
                    if self.ci: self.c.ci_taub_stop(m)
                    else: self.taub.pop(m, None)
            self._store(self.TAUB_HI + 0x1C0, 2, self._load(self.TAUB_HI + 0x1C0, 2) & ~v & 0xFFFF)
            return 0

    def _adc_diag_mode(self):
        return bool(self._load(0xFFFFDCDC, 4) or self._load(0xFF81D11C, 4) or self._load(0xFF81D120, 4))

    def sync_start(self):
        if not self._load(0xFFFFDB00, 1) & 1: return
        tb, tj = self._load(0xFFFFDB10, 2), self._load(0xFFFFDB18, 2) & 0xF
        for m in range(16):
            if (tb >> m) & 1 and not self._taub_on(m): self._taub_start(m)
        self._store(self.TAUB_HI + 0x1C0, 2, self._load(self.TAUB_HI + 0x1C0, 2) | tb)
        for m in range(4):
            if (tj >> m) & 1 and not self._tauj_on(m): self._tauj_start(m)

    def _taub_on(self, m): return bool(self.c.ci_state()[0][m][0]) if self.ci else m in self.taub
    def _tauj_on(self, m): return bool(self.c.ci_state()[1][m][0]) if self.ci else m in self.tauj

    def _taub_master(self, m):
        v = self._tmaster.get(m)                 # cache of CMORm bit 11; cleared by any store to CMOR (see _store)
        if v is None: v = self._tmaster[m] = (self._load(self.TAUB_LO + 0x200 + 4 * m, 2) >> 11) & 1
        return v

    def _taub_start(self, m):
        tps = self._load(self.TAUB_LO + 0x240, 2); cmor = self._load(self.TAUB_LO + 0x200 + 4 * m, 2)
        cks = (cmor >> 14) & 3; prs = (tps >> (4 * cks)) & 0xF; cdr = self._load(self.TAUB_HI + 4 * m, 2)
        if self.ci: self.c.ci_taub_start(m, (cdr + 1) << prs)
        else: self.taub[m] = {"t0": self.c.s.cycles, "period": (cdr + 1) << prs, "k": 0, "md0": cmor & 1}; self._kick()
        if cmor & 1: self.raise_irq(self.TAUB_IRQ0 + m)          # MD0=1: interrupt at count start

    # ---------------------------------------------------------------- TAUJ0 (Fx4-L chapter 15 offsets, split bases)
    TAUJ_HI, TAUJ_LO, TAUJ_IRQ0, TAUJ_HZ, CPU_HZ = 0xFFFFC200, 0xFF811080, 46, 80_000_000, 80_000_000
    IRQ87_HALF = True

    def _install_tauj(self):
        self.tauj = {}          # m -> {"next", "period", "pending"}

        @self.on(self.TAUJ_HI, self.TAUJ_HI + 0x70)
        def _tj(a, n, w, v):
            off = a - self.TAUJ_HI
            if not w:
                if off == 0x50: return sum(1 << m for m in range(4) if self._tauj_on(m))     # TE
                if 0x10 <= off < 0x20 and self._tauj_on((off - 0x10) // 4):                 # CNTm (down counter)
                    m = (off - 0x10) // 4
                    nxt = self.c.ci_state()[1][m][1] if self.ci else self.tauj[m]["next"]
                    return max(0, (nxt - self.c.s.cycles) * self.TAUJ_HZ // self.CPU_HZ)
                return None
            self._store(a, n, v)
            if off < 0x10 and self._tauj_on(off // 4):                                       # CDRm: next reload
                self._tauj_set_pending(off // 4, self._tauj_period(off // 4))
            elif off == 0x54:                                                                # TS
                for m in range(4):
                    if (v >> m) & 1: self._tauj_start(m)
            elif off == 0x58:                                                                # TT
                for m in range(4):
                    if (v >> m) & 1:
                        if self.ci: self.c.ci_tauj_stop(m)
                        else: self.tauj.pop(m, None)
            elif off == 0x68:                                                                # RDT
                for m in range(4):
                    if not (v >> m) & 1: continue
                    if self._tauj_on(m): self._tauj_set_pending(m, self._tauj_period(m))
            return 0

    def _tauj_period(self, m):
        tps = self._load(self.TAUJ_LO + 0x10, 2); cmor = self._load(self.TAUJ_LO + 4 * m, 2)
        prs = (tps >> (4 * ((cmor >> 14) & 3))) & 0xF; cdr = self._load(self.TAUJ_HI + 4 * m, 4)
        return max(1, ((cdr + 1) << prs) * self.CPU_HZ // self.TAUJ_HZ)

    def _tauj_set_pending(self, m, per):
        if self.ci: self.c.ci_tauj_pend(m, per)
        else: self.tauj[m]["pending"] = per

    def _tauj_start(self, m):
        per = self._tauj_period(m)
        if self.ci: self.c.ci_tauj_start(m, per)
        else: self.tauj[m] = {"next": self.c.s.cycles + per, "period": per, "pending": None}; self._kick()
        if self._load(self.TAUJ_LO + 4 * m, 2) & 1: self.raise_irq(self.TAUJ_IRQ0 + m)    # MD0: irq at start

    def dma_transfer(self, ch):
        if self.windows: self.c.dma_transfer(ch); self.dma_count[ch] = self.c.dma_count(ch); return
        b = 0xFFFF7310 + 0x30 * ch
        phys = lambda x: (x | 0xE0000000) if x & 0x10000000 else x
        src, dst = phys(self._load(b + 4, 4)), phys(self._load(b + 0x14, 4))
        cnt, ctrl = self._load(b + 0x22, 2), self._load(b + 0x28, 2)
        unit = 4 if ctrl & 0x4000 else 1
        step = {0: 0, 2: unit, 1: -unit, 3: 0}
        ds, dd = step[(ctrl >> 4) & 3], step[(ctrl >> 6) & 3]
        for _ in range(cnt):
            self.c.write(dst, unit, self.c.read(src, unit)); src += ds; dst += dd
        self.dma_count[ch] += 1

    def dma_hw(self, factor):
        for ch in range(8):
            tf = self._load(0xFFFF7B00 + 2 * ch, 2)
            if tf & 0x8000 and (tf & 0xFF) == factor and self._load(0xFFFF7310 + 0x30 * ch + 0x2A, 1) & 1:
                self.dma_transfer(ch)

    SPI_ID = b"HN62203SR013Y29A"

    def spi_transaction(self, b0):
        phys = lambda x: (x | 0xE0000000) if x & 0x10000000 else x
        src = phys(self._load(0xFFFF73A4, 4)); dst = phys(self._load(0xFFFF7384, 4))
        req = [b0] + [self.c.read(src + 4 * i, 4) & 0xFF for i in range(self._load(0xFFFF73C2, 2))]
        if len(req) > 1: self.sup_disable = (req[1] >> 6) & 1        # master byte1 bit6 = gp-0x6115 shutdown request
        rseq = ((b0 >> 4) - 1) & 0xF
        lines = 1 if (self.p5_edges < 8 or self.sup_disable) else 0          # its disable outputs (port 0 bits 2/3)
        r = [rseq << 4 | (lines << 3) | (lines << 2) | (self.ecm_err << 1), self.SPI_ID[rseq], 0, 0]
        r.append((~sum(r)) & 0xFF)
        for i, x in enumerate(r[:self._load(0xFFFF7392, 2)]): self.c.write(dst + 4 * i, 4, x)
        self._store(0xFFFF739A, 1, self._load(0xFFFF739A, 1) | 0x80)
        self._store(0xFFFF73CA, 1, self._load(0xFFFF73CA, 1) | 0x80)
        self.spi_log.append((self.c.s.cycles, req, r))
        if len(self.spi_log) > 64: self.spi_log.pop(0)

    def _crc(self, base, a, n, w, v):
        off = a - base
        if off == 4:
            if w: self.crc[base] = v & 0xFFFF; return 0
            return self.crc[base]
        if off == 0 and w:
            c = self.crc[base] ^ (v & 0xFFFF)
            for _ in range(16): c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
            self.crc[base] = c; return 0
        return None

    def dataflash(self, base, data):
        self.df_base, self.df = base, bytearray(data)
        self.fcu = {"st": "idle", "cmd": 0, "n": 0, "buf": []}; self.fcu_log = []

        @self.on(0xFF6B0000, 0xFF6B0002)                  # INFERENCES["fcu_program"]
        def _fcucmd(a, n, w, v):
            if not w: return None
            self._fcu_cmd(v & 0xFFFF); return 0

        @self.on(base, base + len(self.df))
        def _df(a, n, w, v):
            if w: return None                                   # CPU stores do not program flash
            off = a - base
            if self._load(0xFF434818, 4) == 0x3B80 and off in (0x50, 0x88): return 2   # STANDINS["df_config_window"]
            return int.from_bytes(self.df[off:off + n], "little")

    def _fcu_cmd(self, v):
        f = self.fcu; sa = self._load(0xFF434808, 4); ea = self._load(0xFF43480C, 4)
        if f["st"] == "idle":
            if v == 0x50: return
            f.update(cmd=v, buf=[], n=0, st="count" if v == 0xE8 else "wait")
            return
        if f["st"] == "count": f["n"] = v; f["st"] = "data" if v else "wait"; return
        if f["st"] == "data":
            f["buf"].append(v)
            if len(f["buf"]) >= f["n"]: f["st"] = "wait"
            return
        if v != 0xD0D0: return
        if f["cmd"] == 0xE8:
            for i, d in enumerate(f["buf"]):
                o = sa + 2 * i
                if 0 <= o < len(self.df) - 1:
                    self.df[o] &= d & 0xFF; self.df[o + 1] &= d >> 8
            self.fcu_log.append(("prog", sa, len(f["buf"]), bytes(b for d in f["buf"] for b in (d & 0xFF, d >> 8))))
        elif f["cmd"] == 0x20:
            lo, hi = max(0, sa), min(len(self.df), ea if ea > sa else sa + 1)
            self.df[lo:hi] = b"\xff" * (hi - lo); self.fcu_log.append(("erase", sa, ea))
        f["st"] = "idle"

    def add_periodic(self, ch, period, phase=None):
        """STAND-IN: raise INTC channel ch every `period` CPU cycles (for sources whose hardware is not modelled)."""
        if self.ci: raise NotImplementedError("add_periodic: not in the C engine (V850_CINTC=0)")
        self._nxok = False
        self.periodic[ch] = {"t0": self.c.s.cycles if phase is None else phase, "period": int(period), "k": 0}

    def update(self, force=False):
        """advance lazy timers to the current cycle count: set RF for every expired interval. next_event() leaves out
        timer channels whose interrupt (and flagged slaves) are masked: their RF is only observable through an IC read,
        which calls update(force=True), or after an unmask write, which invalidates the cache."""
        if self.ci: return
        now = self.c.s.cycles
        if not force and self._nxok and (self._nx is None or now < self._nx): return   # nothing unmasked due
        self._nxok = False; self._in_update = True
        try: self._update(now)
        finally: self._in_update = False

    def _update(self, now):
        for ch, t in self.periodic.items():
            k = (now - t["t0"]) // t["period"]
            if k > t["k"]: t["k"] = k; self.raise_irq(ch)
        for m, t in self.tauj.items():
            while now >= t["next"]:
                self.raise_irq(self.TAUJ_IRQ0 + m)
                if m == 0 and self.IRQ87_HALF: self.events.append((t["next"] + t["period"] // 2, 87))   # STANDINS["irq87_source"]
                if t["pending"]: t["period"] = t["pending"]; t["pending"] = None
                t["next"] += t["period"]
        if self.events:
            due = [e for e in self.events if e[0] <= now]
            for e in due:
                if e[1] == 87: self.dma_hw(0x14)                      # STANDINS["dma_hw_trigger"]
                self.raise_irq(e[1]); self.events.remove(e)
        for base, ch in self.TIMERS.items():
            t = self.tim[base]
            if not t["run"] or ch is None: continue
            p = t["cmp"] + 1; k = (now - t["t0"]) // p
            if k > t.get("k", 0): t["k"] = k; self.raise_irq(ch)
        for m, t in list(self.taub.items()):
            if not self._taub_master(m) and m - 1 in self.taub: continue          # slave: flagged with its master
            k = (now - t["t0"]) // t["period"]
            if k > t["k"]:
                t["k"] = k; self.raise_irq(self.TAUB_IRQ0 + m)
                s_ = m + 1                                                          # INFERENCES["taub_slave"]
                while s_ < 16 and s_ in self.taub and not self._taub_master(s_):
                    self.raise_irq(self.TAUB_IRQ0 + s_); s_ += 1

    def next_event(self):
        if self.ci: return None
        if self._nxok: return self._nx
        best = self._next_event()
        self._nx = best; self._nxok = True
        return best

    def _taub_masked(self, m):
        """master m and every slave it flags have MK=1 (INTC) -> its expiries need no core stop"""
        if not (self.ic(self.TAUB_IRQ0 + m) & 0x80): return False
        s_ = m + 1
        while s_ < 16 and s_ in self.taub and not self._taub_master(s_):
            if not (self.ic(self.TAUB_IRQ0 + s_) & 0x80): return False
            s_ += 1
        return True

    def _next_event(self):
        best = None
        for base, ch in self.TIMERS.items():
            t = self.tim[base]
            if not t["run"] or ch is None: continue
            p = t["cmp"] + 1; nxt = t["t0"] + (t.get("k", 0) + 1) * p
            best = nxt if best is None else min(best, nxt)
        for t in [t for m, t in self.taub.items() if (self._taub_master(m) or m - 1 not in self.taub) and not self._taub_masked(m)] + list(self.periodic.values()):
            nxt = t["t0"] + (t["k"] + 1) * t["period"]
            best = nxt if best is None else min(best, nxt)
        for nxt in [t["next"] for t in self.tauj.values()] + [e[0] for e in self.events]:
            best = nxt if best is None else min(best, nxt)
        return best

    # ---------------------------------------------------------------- reports
    def report(self, limit=60):
        rows = []
        for (a, n, w), (pc, v) in list(self.first.items())[:limit]:
            rows.append("  %08x %d %s x%-7d first@%08x%s" % (a, n, "W" if w else "R", self.count[(a, n, w)], pc,
                                                         "" if v is None else " =%x" % v))
        return "\n".join(rows)
