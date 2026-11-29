"""Boot runner (M2): flash image + RAM + periph.Periph, run from the reset handler, detect spins, report progress.
  python3 boot.py [ridge|pilot] [max_steps]
"""
import math, sys, collections
import v850, periph, smoke_boot, fcn, paths

RAM_LO, RAM_HI = 0xFEDE0000, 0xFEE10000      # generous; exact RAM size per part is OPEN
import os
DATAFLASH = os.environ.get("V850_DATAFLASH")
DF_BASE = 0x02000000  # path to a 32 KB data-flash dump, if we get one


def make(which="ridge"):
    c = v850.CPU(strict=True)
    c.add_region(0, smoke_boot.image(which), readonly=True)
    ram = c.add_region(RAM_LO, b"", size=RAM_HI - RAM_LO)
    # Data flash (32 KB). Base: the boot's flash library picks 0xFE000000 only if 0xFF77201C holds a written 1
    # (0x2E9C), else 0x02000000; the car RAM snapshot has the chosen base fedfa8a8 = 0x02000000 -> mapped there
    # (0xFF77201C reads 0, periph.py). Contents NOT dumped -> erased (0xFF) unless a dump is given.
    df = DATAFLASH and open(DATAFLASH, "rb").read() or seed_dataflash(which)
    p = periph.Periph(c); c.set_periph(p)
    p.fcn0, p.fcn1 = fcn.FCN(p, 0xFF480000, "FCN0"), fcn.FCN(p, 0xFF4A0000, "FCN1")
    p.dataflash(DF_BASE, df)          # served by periph (config-window reads differ, see STANDINS["df_config_window"])
    c.s.pc = 0x0             # reset vector (byte 0 restored, proven by the boot checksum)
    return c, p, ram


def ramdump(which): return paths.need_env("V850_RAMDUMP_" + which.upper(), "your RAM dump (0xFEDFA800-0xFEDFFFFF) of car '%s'" % which)
SNAP_BASE = 0xFEDFA800
# Per car: RAM dump (0xFEDFA800-0xFEDFFFFF), table image, EEPROM item table (23 x {ram u32, size u16, area u8}) and
# data-flash area table (12 B rows) in that image.
# 'ridge' has the same item/area table contents as 'pilot', 4 bytes later; ADC copy tables at the same offsets (0x12A1C/0x12A64).
CARS = {"pilot": (None, "pilot", 0x14F30, 0x14EDC),      # None = RAM dump path, resolved lazily from V850_RAMDUMP_<NAME>
        "ridge": (None, "ridge", 0x14F34, 0x14EE0)}
# RAM layout differs locally between builds. Stand-in code names variables by their Pilot A070 gp offset; VARMAP gives
# the image's own offset. Ridgeline values from m3-style code matching (pilot ld/st gp sites -> matched ridge site,
# majority of displacements), cross-checked by decompiling 0x45E94 (7A87->7A88) and 0x44372 (7CA2/7CB8/7B0E same).
VARMAP = {"ridge": {0x7A87: 0x7A88, 0x7A82: 0x7A83, 0x6138: 0x6128, 0x612A: 0x611A, 0x61DA: 0x61CA,
                    0x62FC: 0x62EC, 0x630C: 0x62FC,          # confirmed / pending fault bitmaps (paired by caller role) 0x660E: 0x65FE, 0x5A3C: 0x5A30,
                    0x61FE: 0x61EE, 0x61FC: 0x61EC, 0x61FA: 0x61EA, 0x61F8: 0x61E8, 0x61F6: 0x61E6, 0x61F4: 0x61E4}}
# Code addresses, same convention (Pilot A070 address -> image's own). Matched by bytes (>= 58/64) and checked by
# decompiling: fault confirm 0x53820 -> 0x53BA4 and heal 0x53C02 -> 0x53F4A (each calls the bitmap setter whose
# offset is the VARMAP pair above); background idle loop 0x519B0-0x519D6 -> 0x51D4E-0x51D74.
CODEMAP = {"ridge": {0x53820: 0x53BA4, 0x53C02: 0x53F4A, 0x519B0: 0x51D4E, 0x519D6: 0x51D74}}
def gv(which, off):
    """address of the variable the Pilot A070 build keeps at gp-off, in image `which`"""
    return GP - VARMAP.get(which, {}).get(off, off)
def ca(which, a):
    """address of the Pilot A070 code location `a` in image `which`"""
    return CODEMAP.get(which, {}).get(a, a)
FAULT_FN = {w: ca(w, 0x53820) for w in ("pilot", "pilot_port", "ridge")}     # fault logger (r6 = code)
def image_arg(img):
    """tool argument -> (image name, V850_APP path or None).
    'pilot' / 'ridge' / 'pilot_port' : the image named by V850_IMAGE_<NAME> as is
    'ridge:build.bin'                : that car's image with the plain application payload build.bin laid over its app area
    'build.bin'                      : same, car taken from env V850_CAR (default pilot)"""
    if ":" in img and not os.path.exists(img):
        n, p = img.split(":", 1); return n, os.path.abspath(p)
    if os.path.isfile(img): return os.environ.get("V850_CAR", "pilot"), os.path.abspath(img)
    return img, None


def car(which):
    k = "pilot" if which.startswith("pilot") else which
    if k not in CARS: return None
    c = CARS[k]
    return (ramdump(k),) + tuple(c[1:])
GP = 0xFEE03400


def seed_hooks(which):
    """'Seed from RAM' (design choice): data flash is not dumped, so EEPROM-derived values are written
    from the Pilot RAM snapshot at the point the app consumes them. Each seed is a STAND-IN for the EEPROM read."""
    if not which.startswith("pilot"): return {}
    snap = open(ramdump("pilot"), "rb").read()
    def key(c):          # FUN_359F8 (variant record select) reads the 5-char key at gp-0x632C via FUN_41B72
        a = GP - 0x632C; k = snap[a - SNAP_BASE:a - SNAP_BASE + 5]
        for i, b in enumerate(k): c.write(a + i, 1, b)
        return "variant key %r" % k
    return {0x359F8: key}


def seed_dataflash(which):
    """STANDINS['seed_dataflash']: EEPROM items from the RAM snapshot, at the app's primary/backup data-flash slots."""
    import struct
    df = bytearray(b"\xff" * 0x8000)
    cf = car(which)
    if not cf: return bytes(df)
    snap = open(cf[0], "rb").read(); img = smoke_boot.image(cf[1]); items, areas = cf[2], cf[3]
    bank = struct.unpack_from("<I", snap, gv(which, 0x5A3C) - SNAP_BASE)[0]
    for i in range(23):
        ram, size, area = struct.unpack_from("<IHB", img, items + 8 * i)
        dfo, rbase, boff = struct.unpack_from("<IIH", img, areas + 12 * area)
        blk = snap[ram - SNAP_BASE:ram - SNAP_BASE + size]
        prim = ram - rbase + dfo + (bank * 0xC00 if area == 2 else 0)
        for o in (prim, prim + boff): df[o:o + size] = blk
    return bytes(df)


class MotorPlant:
    """STANDINS['motor_plant']: ideal current loop. Phase currents U/V/W (ADC ch0/1/2 -> gp-0x7B64/7B5E/7B62, offsets
    gp-0x7C72/70/6E, gains gp-0x61FE/61FA/61F6 (+) and 61FC/61F8/61F4 (-) >>15, then x0x1ECC>>16 -> gp-0x7AD0/7ACE/7ACC
    -> struct gp-0x7E78 (= *gp-0x4CC4) read by the 4 kHz law 0x2D15E, minus learned zero offsets gp-0x4CBC) follow the
    firmware's own phase-current reference gp-0x4CA0/4C9E/4C9C (the fault-64 reference, 0x3D41A) with a first-order lag
    TAU, only while the control run flag gp-0x4CF4 == 1 and the PWM is enabled. Zero current = the car snapshot raw
    values. NOT a physical motor: it does not exercise the current regulator (duties are ignored)."""
    TAU = 0.0003            # s; closed current-loop time constant stand-in (~500 Hz)
    def __init__(self, p, which="pilot"):
        self.p = p; self.w = which; self.base = {ch: p.adc_normal[ch] for ch in (0, 1, 2)}
        self.i = [0.0, 0.0, 0.0]; self.cy = None
    def step(self):
        c = self.p.c; cy = c.s.cycles
        if self.cy == cy: return
        on = c.read(gv(self.w, 0x4CF4), 1) == 1 and self.p._load(0xFF82E200, 1) == 0x7E
        ref = [((c.read(gv(self.w, 0x4CA0) + 2 * k, 2) ^ 0x8000) - 0x8000) if on else 0 for k in range(3)]
        a = 1.0 if self.cy is None else 1.0 - math.exp(-(cy - self.cy) / 80e6 / self.TAU)
        self.i = [x + (r - x) * a for x, r in zip(self.i, ref)]; self.cy = cy
    def adc(self, ch):
        self.step(); c = self.p.c; i = self.i[ch]
        x = i * 65536.0 / 0x1ECC                                   # 7AD0 units -> (raw - offset) * gain >> 15
        g = c.read(gv(self.w, 0x61FE - 4 * ch) if x >= 0 else gv(self.w, 0x61FC - 4 * ch), 2) or 32768
        return max(0, min(0xFFF0, int(round(self.base[ch] + x * 32768.0 / g)))) & 0xFFF0


def sensor_standins(p, which):
    """STANDINS['adc_snapshot']: ADC results from the Pilot RAM snapshot, mapped through the app's own copy tables."""
    import struct
    cf = car(which)
    if not cf: return
    snap = open(cf[0], "rb").read(); img = smoke_boot.image(cf[1])
    def tab(base):
        return [struct.unpack_from("<H", snap, struct.unpack_from("<I", img, base + 4 * i)[0] - SNAP_BASE)[0] for i in range(18)]
    p.adc_normal, p.adc_diag = tab(0x12A1C), tab(0x12A64)
    # Motor angle sensor sin/cos (ADC ch5 -> gp-0x7B66 -> 7CB4, ch3 -> gp-0x7B68 -> 7CB6, minus centre 7C78/7C7C).
    # The app first measures the centre (0x43A54, 16 samples in [29189, 36543], fault 12) and then checks
    # sin^2+cos^2 (0x50696, fault 120). Car: centre 32656/32739, live 38016/52064 (amplitude 3068, angle ~15.5 deg).
    # STAND-IN: centre values until the app's centre calibration is done (gp-0x7D6C == 2), then the car's live values.
    live = {3: p.adc_normal[3], 5: p.adc_normal[5]}
    centre = {3: struct.unpack_from("<H", snap, gv(which, 0x7C7C) - SNAP_BASE)[0],
              5: struct.unpack_from("<H", snap, gv(which, 0x7C78) - SNAP_BASE)[0]}
    # Switched supply after the power relay (ADC ch13 -> gp-0x7B54 -> 7CB8 = x0x1E8B>>15; car 41232 -> 9838):
    # present only while the relay output pin P4.6 is on (Pilot mirrors it at gp-0x660E; Ridgeline layout differs); fault 6 (0x48720) flags voltage
    # with the relay off. STAND-IN: car value when on, 0 when off (no closing delay).
    ch13 = p.adc_normal[13]
    car6 = p.adc_normal[6]
    CUR_GAIN = 100000.0   # STAND-IN scale (raw counts per unit duty imbalance); real value needs the motor plant (M4)
    car_phase = {ch: p.adc_normal[ch] for ch in (15, 16, 17)}
    PHASE_BIAS = 0.33   # STAND-IN: phase bias with the switched outputs off (steps 10/11 need 1.0 V < V < 0.54 Vb + 0.3 V)
    p.adc_dyn = {}                    # per-channel overrides set by a replay driver (raw ADC values)
    p.plant = MotorPlant(p, which) if os.environ.get("V850_PLANT", "ideal") == "ideal" else None
    def hook(ch):
        if ch in p.adc_dyn: return p.adc_dyn[ch]
        if ch in (0, 1, 2) and p.plant: return p.plant.adc(ch)
        if ch in (3, 5): return (live if p.c.read(gv(which, 0x7D6C), 1) == 2 else centre)[ch]
        if ch == 13: return ch13 if (p._load(0xFFFF8010, 2) >> 6) & 1 else 0     # relay pin P4.6 (PSR4 via 0x56B78/0x56EF6)
        if ch == 6:                   # motor current sense (-> 7CA2 = (raw-0x268B)*0xA7D6>>16); STANDINS["current_sense"]
            relay = p._load(0xFFFFC414, 2) != 0; predrv = (p._load(0xFFFF8004, 2) >> 9) & 1 and not p.sup_disable
            if relay and predrv and p._load(0xFF82E200, 1) == 0x7E and p.c.read(gv(which, 0x7A87), 1) == 0:
                d = [p._load(0xFFFFCCB0 + 4 * i, 2) for i in range(3)]; per = max(1, p._load(0xFFFFCC58, 4))
                imb = (max(d) - min(d)) / per                    # duty imbalance -> motor current at standstill
                return min(0xFFF0, int(car6 + CUR_GAIN * imb)) & 0xFFF0
            return car6
        if ch in (15, 16, 17):        # motor phase voltages (STANDINS["inverter"]; -> 7C9E/9C/9A = raw x0x130B>>13 mV)
            vb = p.c.read(gv(which, 0x7B0E), 2) * 8192 / 0x130B
            predrv = (p._load(0xFFFF8004, 2) >> 9) & 1 and not p.sup_disable
            cc = p._load(0xFFFFCC00, 2); k = {15: 0, 16: 1, 17: 2}
            drv = {}
            for i in range(3):
                hi, lo = (cc >> (1 + 2 * i)) & 1, (cc >> (2 + 2 * i)) & 1
                if hi and not lo: drv[i] = vb
                elif lo and not hi: drv[i] = 0.0
            relay = p._load(0xFFFFC414, 2) != 0           # motor phase relay = TAUB0 ch5 duty (gp-0x660C via 0x42B0E)
            if predrv and drv:
                if k[ch] in drv: v = drv[k[ch]]
                elif relay: v = sum(drv.values()) / len(drv)       # windings tie undriven phases to the driven ones
                else: v = PHASE_BIAS * vb
            elif predrv and p._load(0xFF82E200, 1) == 0x7E:
                return car_phase[ch]
            else:
                v = PHASE_BIAS * vb
            return int(v) & 0xFFF0
        return None
    p.adc_hook = hook
    # Diag references: three fixed levels, low/mid/high = level 1/2/3. The dump catches the rotating pattern at any
    # phase (Pilot (1,2,3) by position, Ridgeline (2,3,1)), so group by position mod 3 and assign by value.
    lv = [[v for ch, v in enumerate(p.adc_diag) if ch % 3 == k] for k in range(3)]
    p.adc_level = dict(zip((1, 2, 3), sorted(int(round(sum(x) / len(x))) & 0xFFF0 for x in lv)))


# Replay boot point: where the original 8M-step boot ended under the Python peripheral path.
# Fixed in cycles so every mode (Python or C INTC) starts replay from the same instant; keeps golden/base2 valid.
BOOT_CYCLES = 11_179_343


def run(c, maxs, chunk=50000, p=None, hooks=None, until=None, exact_hooks=False):
    """event-driven: run until the next timer event (cycle limit) or chunk, then update peripherals.
    exact_hooks (opt-in, 2026-11-19): the core ignores stops on the FIRST instruction of every c.run() (v850_run `&& i`),
    so a hook PC where the previous run ended (cycle limit / EIRET / IRQ / chunk) was skipped. With exact_hooks the hook
    fires there too (once per (pc, steps)). Default off keeps every golden reference bit-identical."""
    buckets = collections.Counter(); hist = []
    start = c.s.steps
    hooks = hooks or {}; c.set_stops(list(hooks)); fired = []
    last = None
    if p: c.set_irq_stop(not p.ci)                # C engine: accept/EIRET bookkeeping stays inside the core
    while c.s.steps - start < maxs:
        if p and not p.ci: p.update(); p.irq_offer()
        nxt = p.next_event() if p else None
        if until is not None:
            if c.s.cycles >= until: return 12, buckets, hist          # exact stop (replay: inject on the 1 ms cycle)
            nxt = until if nxt is None else min(nxt, until)
        c.set_cycle_limit(nxt if nxt else 0)
        if exact_hooks and c.s.pc in hooks and (c.s.pc, c.s.steps) != last:
            last = (c.s.pc, c.s.steps); fired.append(hooks[c.s.pc](c))
        st = c.run(chunk)
        if st == 11 and p: p.irq_accepted(); continue
        if st == 14: continue                    # EIRET: re-arbitrate pending interrupts
        if st == 1 and c.s.pc in hooks:
            if (c.s.pc, c.s.steps) != last: last = (c.s.pc, c.s.steps); fired.append(hooks[c.s.pc](c))
            c.step(); continue
        b = c.s.pc & ~0x3F; buckets[b] += 1; hist.append(b)
        if st not in (2, 12): return st, buckets, hist   # 13 = write watch hit
    return 2, buckets, hist


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "ridge"; maxs = int(float(sys.argv[2])) if len(sys.argv) > 2 else 20_000_000
    c, p, ram = make(which)
    if os.environ.get("V850_SENSORS", "1") == "1": sensor_standins(p, which)
    st, buckets, hist = run(c, maxs, p=p, hooks=seed_hooks(which))
    print("status:", c.status_str(), "pc %08x steps %d" % (c.s.pc, c.s.steps))
    print("psw %08x sp %08x lp %08x" % (c.psw, c.s.r[3], c.s.r[31]))
    print("pc buckets:", [("%08x" % b, k) for b, k in buckets.most_common(8)])
    print("last buckets:", ["%08x" % b for b in hist[-8:]])
    print("stand-ins active:", list(periph.STANDINS), " inferences:", list(periph.INFERENCES))
    print("emulated time %.3f s (80 MHz assumed)" % (c.s.cycles / 80e6))
    print("interrupts accepted:", dict(p.irq_count), "in-service:", p.inservice)
    print("peripheral registers touched: %d" % len({a for a, n, w in p.first}))
    print(p.report(40))


if __name__ == "__main__":
    main()
