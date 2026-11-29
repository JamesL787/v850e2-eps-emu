"""Emulated reflash of the V850 EPS (Ridgeline T6Z / Pilot TG7) through its own bootloader, driven like a UDS flasher.

  CAR=ridge|pilot python3 flash_emu.py APP.bin --crypto mycrypto.py [--interrupt N] [--from-boot IMG.bin] [--out PREFIX] [--stmin MS]

Phases (each request/response logged with emulated time):
  app   : 3E 00, 22 F181, 10 03, 27 01/02 (seed/key from your crypto module), 10 02     (on the running stock app)
  boot  : the app parks interrupts, drains its EEPROM queue, jumps to boot 0x8134, which copies the loader
          0xC100-0xFCFF to RAM 0xFEDFB400 and runs it (all real code; nothing patched)
  flash : 31 01 FF00, 2E F101 <H5 keys>, 34 00 44 <start> <len>, 36 x N (512 B encrypted payload each), 37,
          31 01 FF01, 11 01
--interrupt N   : stop after N TransferData blocks (power loss); the flash contents at that moment are saved
--from-boot IMG : cold-boot IMG (e.g. a saved interrupted flash) instead of the stock app; the tester then runs the
                  sequence against whatever answers (boot UDS server when the app is invalid)
Flash library (internal ROM firmware, not in any dump) = high-level stand-in at the RAM trampoline 0xFEDFFFF0
(see FCL below). Output: PREFIX.log, PREFIX.flash.bin (0x0-0x5FFFF after the run).
"""
import _env, paths  # noqa: F401  (sys.path + data/out locations)
import sys, os, struct, collections, argparse, hashlib, time
HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument("app", help="plain application payload (bin)"); ap.add_argument("--crypto", required=True, help="python file with KEYS/key_for/encode (see below)"); ap.add_argument("--start", default="0x10000"); ap.add_argument("--interrupt", type=int); ap.add_argument("--from-boot")
ap.add_argument("--out"); ap.add_argument("--stmin", type=float, default=0.25, help="tester CF spacing floor, ms")
ap.add_argument("--fine", action="store_true", help="CFs really spaced at --stmin (default: 1 ms grid)")
ap.add_argument("--gap", type=float, default=0.0, help="ms idle before each request (tester turnaround)")
ap.add_argument("--retry", type=int, default=0, help="resend a 36 block (same seq) up to N times after --block-timeout")
ap.add_argument("--block-timeout", type=float, default=5.0)
ap.add_argument("--max-secs", type=float, default=200.0); ap.add_argument("--skip-2e", action="store_true")
ap.add_argument("--wrong-keys", action="store_true"); ap.add_argument("--no-reset", action="store_true")
A = ap.parse_args()
CAR = os.environ.get("CAR", "ridge")
import smoke_boot
STOCK_IMG = smoke_boot._image("ridge" if CAR == "ridge" else "pilot")
if A.from_boot:
    START_IMG = open(A.from_boot, "rb").read(); assert len(START_IMG) == 0x60000
    smoke_boot.image = lambda w: START_IMG
else:
    START_IMG = STOCK_IMG
import run_m4, boot

# ------------------------------------------------------------------ payload + user-supplied crypto
# The wire encoding of the payload and the UDS security-access seed->key function are manufacturer secrets and are NOT
# part of this package. Supply them in a Python file (--crypto mycrypto.py) defining:
#     KEYS: bytes (3)            sent with 2E F101 (the loader's own decode keys)
#     key_for(seed: int) -> int  security-access key for a 16-bit seed
#     encode(plain: bytes) -> bytes   plain application payload -> bytes sent in 36 blocks
import importlib.util
_sp = importlib.util.spec_from_file_location("user_crypto", A.crypto); CRYPTO = importlib.util.module_from_spec(_sp); _sp.loader.exec_module(CRYPTO)
KEYS = bytes(CRYPTO.KEYS); key_for = CRYPTO.key_for
plain = open(A.app, "rb").read(); START = int(A.start, 0); LEN = len(plain); ENC = bytes(CRYPTO.encode(plain))
assert len(ENC) == LEN
EXPECT = STOCK_IMG[:START] + plain + STOCK_IMG[START + LEN:]

# ------------------------------------------------------------------ emulator
r, on_ms = run_m4.setup(paths.data("seg9.pkl"), 54.4, 27.0, "ridge" if CAR == "ridge" else "pilot")
c = r.c; fc = r.p.fcn0
r.exact_hooks = True                    # hooks also fire on the first instruction of a run chunk (FCL trampoline)
OVW = []
_inj0 = fc.inject
RING = collections.deque(maxlen=400)
def _inj(cid, data, ext=False):
    if cid == REQ: RING.append((round(tl(), 5), 'T>', bytes(data).hex()))
    _m = None
    before = getattr(fc, 'overwrites', 0); m = _inj0(cid, data, ext)
    if m is not None and m < 6 and cid != REQ and 0xFEDFB400 in marks: log('FOREIGN FRAME into loader buffer', m, hex(cid), ext, bytes(data).hex())
    if getattr(fc, 'overwrites', 0) != before: OVW.append((round(tl(), 5), hex(cid), m, bytes(data[:2]).hex()))
    if getattr(fc, 'hist_ovf', 0) != _inj.ovf: _inj.ovf = fc.hist_ovf; log('RX HISTORY OVERFLOW at', hex(cid), bytes(data[:3]).hex(), 'pc %08x' % c.s.pc, 'blocks done', c.read(0xfedfb062, 2), 'hist', list(fc.rx_hist))
    return m
_inj.ovf = 0
fc.inject = _inj
fc.prefer_empty = True                  # receive into an empty matching buffer first (fcn.inject, INFERENCE)
fc.full_reset = True                    # GOM reset also unconfigures message buffers (fcn.unit_reset, INFERENCE)
FLASH = c._bufs[0]                      # region 0 backing store (CPU stores are refused, the FCL stand-in writes here)
assert bytes(FLASH[0:0x60000]) == START_IMG
tl = lambda: (c.s.cycles - r.c0) / 80e6
LOG = []
def log(*a):
    LOG.append("%9.4f  " % tl() + " ".join(str(x) for x in a))
    print(LOG[-1], flush=True)

r.p.regs[0xFF434800] = 0x80             # FCL precondition the loader checks (caa4: FLMD/self-programming enable bit)

class FCL:
    """Stand-in for the internal-ROM self-programming firmware called through the 16-byte trampoline the loader
    copies from flash 0x90 to RAM 0xFEDFFFF0 (loader 0xCC5E/0xCC80). Calling convention (from the loader's wrappers
    0xC4AC-0xC8FC, 0xC93C, 0xF70C/F72C/F748/F764): r6 = command, r7/r8/r9 = args, r10 = 5th arg; returns r10:
    0 done, 0xFF busy (poll with command 1), other = error.  Commands used by the reflash path:
      0  open (r7=1) / close (r7=0)          0x1B set frequency (r7 = MHz, 0x50)
      5  erase one 32 KB block r7 (loader iterates start..end itself, 0xC93C)
      6  write r9 words from RAM r7 to flash r8          9  read r9 words flash r7 -> RAM r8
      1  status of the running command
    Timing (stand-in, not measured): block erase ERASE_S, write 1 ms per 128 words. Writes AND into flash
    (a write over non-blank cells is recorded as a violation)."""
    ERASE_S = float(os.environ.get("FCL_ERASE_S", "0.25"))
    def __init__(self):
        self.busy_until = 0; self.pending = None; self.ops = []; self.viol = []; self.calls = collections.Counter()
    def __call__(self, cc):
        cmd, a, b, n = cc.s.r[6], cc.s.r[7], cc.s.r[8], cc.s.r[9]
        self.calls[cmd] += 1; now = cc.s.cycles; ret = 0
        if cmd == 1:
            if self.pending and now < self.busy_until: ret = 0xFF
            elif self.pending: self._finish(); ret = 0
        elif cmd == 5:
            if not 2 <= a <= 11: self.viol.append(("erase outside app blocks", a))
            self.pending = ("erase", a); self.busy_until = now + int(self.ERASE_S * 80e6); ret = 0xFF
        elif cmd == 6:
            data = bytes(cc.read(a + i, 1) for i in range(4 * n))
            self.pending = ("write", b, data); self.busy_until = now + int(80e6 * 0.001 * max(1, n) / 128); ret = 0xFF
        elif cmd == 9:
            for i in range(4 * n): cc.write(b + i, 1, FLASH[a + i])
            self.pending = ("read", a, n); self.busy_until = now + 800; ret = 0xFF
        elif cmd in (0, 0x1B): ret = 0
        else: self.ops.append(("unknown cmd", cmd, a, b, n)); ret = 0
        if cmd != 1: self.ops.append((round(tl(), 4), cmd, hex(a), hex(b), n))
        cc.s.r[10] = ret; cc.s.pc = cc.s.r[31]
    def _finish(self):
        p = self.pending; self.pending = None
        if p[0] == "erase":
            lo = p[1] * 0x8000; FLASH[lo:lo + 0x8000] = b"\xff" * 0x8000
        elif p[0] == "write":
            dst, data = p[1], p[2]
            if not 0x10000 <= dst and dst + len(data) <= 0x60000: self.viol.append(("write outside app", hex(dst)))
            if any(FLASH[dst + i] != 0xFF for i in range(len(data))): self.viol.append(("write over non-blank", hex(dst)))
            for i, d in enumerate(data): FLASH[dst + i] &= d
fcl = FCL()
r.hooks[0xFEDFFFF0] = fcl
marks = {}
for pc, name in ((0x8134, "app -> boot 0x8134 (warm entry)"), (0x8000, "boot 0x8000 UDS server (cold, app invalid)"),
                 (0xFEDFB400, "loader running in RAM 0xFEDFB400"), (0x47558, "app entry 0x47558"),
                 (0x4000, "boot 0x4000 CAN window module"), (0x0, "RESET VECTOR 0x0"), (0x1080, "boot start 0x1080"),
                 (0x1c54, "boot wait-for-watchdog-reset FUN_1C54"), (0x1254, "boot main FUN_1254"),
                 (0x60, "vector 0x60"), (0x70, "vector 0x70"), (0x40, "vector 0x40"), (0x50, "vector 0x50"), (0x30, "vector 0x30"),
                 (0x10, "vector 0x10"), (0x20, "vector 0x20"), (0x80, "vector 0x80"), (0xFEDFE4F0, "loader wait-for-reset loop 0xF1F0 (RAM)")):
    def _mk(pc, name):
        def h(cc):
            if pc == 0 and 0xFEDFB400 in marks and pc not in marks:
                log("LOADER CRASH -> reset vector: fcn resets %s rx_hist %s cfg bufs %s" % (getattr(fc, "resets", 0), list(fc.rx_hist),
                    [(m, hex(b["id"]), hex(b["strb"]), hex(b["ctl"])) for m, b in enumerate(fc.mb) if b["ctl"] & 1][:10]))
            if pc not in marks: marks[pc] = tl(); log("MARK", name, "lp %08x sp %08x r6 %08x eipc %08x fepc %08x" % (cc.s.r[31], cc.s.r[3], cc.s.r[6], cc.s.sr[0], cc.s.sr[2]))
        return h
    r.hooks[pc] = _mk(pc, name)
c.set_stops(list(r.hooks))

# ------------------------------------------------------------------ tester (ISO-TP on 0x18DA30F1 / 0x18DAF130)
REQ, RSP = 0x18DA30F1, 0x18DAF130
seen = len(fc.tx_log)
def step(dt=0.00025):
    if A.fine and dt < 0.001:                # true sub-ms step (replay injection / sensor update stay on the 1 ms grid)
        until = c.s.cycles + int(dt * 80e6)
        while c.s.cycles < until:
            st, _, _ = boot.run(c, 1 << 40, p=r.p, hooks=r.hooks, until=until, exact_hooks=True)
            if st not in (2, 12): raise SystemExit("core stop %s %s" % (st, c.status_str()))
        return
    st = r.advance(dt, on_ms)
    if st not in (0, 12): raise SystemExit("core stop %s %s" % (st, r.core_stop))
def frames():
    global seen
    out = []
    for cy, cid, ext, d, m in fc.tx_log[seen:]:
        if ext and cid == RSP: out.append(bytes(d))
    seen = len(fc.tx_log); return out
def inject(d): fc.inject(REQ, bytes(d).ljust(8, b"\x00"), ext=True)

def request(msg, timeout=3.0, quiet=False, expect_final=True):
    """send one UDS request (single/multi frame), wait for the final response (7F xx 78 = pending, keep waiting)"""
    msg = bytes(msg)
    if A.gap:
        t0 = tl()
        while tl() < t0 + A.gap / 1000: step(min(0.00025, A.gap / 1000))
    if not quiet: log("REQ", msg[:12].hex() + ("..(%d B)" % len(msg) if len(msg) > 12 else ""))
    frames()
    if len(msg) <= 7: inject(bytes([len(msg)]) + msg)
    else:
        inject(bytes([0x10 | (len(msg) >> 8), len(msg) & 0xFF]) + msg[:6]); pos = 6; sn = 1
        t_end = tl() + 1.0; fcf = None
        while fcf is None:
            step()
            for f in frames():
                if f[0] >> 4 == 3: fcf = f
            if tl() > t_end: log("NO FLOW CONTROL"); return None
        if not getattr(request, "fc_logged", False): request.fc_logged = True; log("NOTE ECU flow control", fcf.hex(), "(BS %d, STmin %#x)" % (fcf[1], fcf[2]))
        bs, stm = fcf[1], fcf[2]; stm_s = max(A.stmin / 1000, (stm / 1000 if stm <= 0x7F else 0.0001)); cnt = 0
        while pos < len(msg):
            inject(bytes([0x20 | (sn & 15)]) + msg[pos:pos + 7]); pos += 7; sn += 1; cnt += 1
            step(stm_s)
            if bs and cnt == bs and pos < len(msg):
                fcf = None; t_end = tl() + 1.0
                while fcf is None:
                    step()
                    for f in frames():
                        if f[0] >> 4 == 3: fcf = f
                    if tl() > t_end: log("NO FLOW CONTROL (block)"); return None
                cnt = 0
    t_end = tl() + timeout; buf = None; need = 0
    while tl() < t_end:
        step()
        for f in frames():
            pci = f[0] >> 4
            if pci == 0: resp = f[1:1 + (f[0] & 15)]
            elif pci == 1: need = ((f[0] & 15) << 8) | f[1]; buf = bytearray(f[2:8]); inject([0x30, 0, 0]); continue
            elif pci == 2 and buf is not None:
                buf += f[1:8]
                if len(buf) < need: continue
                resp = bytes(buf[:need]); buf = None
            else: continue
            if not quiet or resp[0] == 0x7F: log("RSP", resp.hex())
            if resp[0] == 0x7F and len(resp) >= 3 and resp[2] == 0x78:
                t_end = tl() + timeout; continue
            return resp
    if expect_final: log("TIMEOUT (%.1f s) waiting for response to %s" % (timeout, msg[:4].hex()))
    return None


def unlock(max_wait=15.0):
    if request([0x10, 0x03]) is None: return False
    t_end = tl() + max_wait
    while tl() < t_end:
        rsp = request([0x27, 0x01])
        if rsp and rsp[0] == 0x67:
            seed = struct.unpack(">H", rsp[2:4])[0]; k = key_for(seed)
            log("NOTE seed %#06x -> key %#06x" % (seed, k))
            rsp = request([0x27, 0x02, k >> 8, k & 0xFF]); return bool(rsp and rsp[0] == 0x67)
        t0 = tl()
        while tl() < t0 + 1.0: step(0.001)
    return False

# ------------------------------------------------------------------ run
t_wall = time.time()
step(0.3)
request([0x3E, 0x00]); rsp = request([0x22, 0xF1, 0x81])
if rsp: log("NOTE F181 =", rsp[3:].rstrip(b"\0").decode(errors="replace"))
ok = unlock()
log("NOTE security", "OK" if ok else "FAILED")
rsp = request([0x10, 0x02], timeout=5.0)
blocks = 0; result = "incomplete"; RETRIES = []
def diag(tag):
    rb = lambda a, n=1: c.read(a, n)
    log("DIAG", tag, "pc %08x psw %08x" % (c.s.pc, c.psw), "fac05 sess %d fac11 st %d fac06 %d fac0d sec %d fae3a %d" % (
        rb(0xfedfac05), rb(0xfedfac11), rb(0xfedfac06), rb(0xfedfac0d), rb(0xfedfae3a)),
        "volt ff008 %#x (gate > 0x303F)" % rb(0xfedff008, 2), "aa00 len %d sid %02x" % (rb(0xfedfaa00, 2), rb(0xfedfaa02)),
        "rx %d drop %d" % (fc.rx_count, fc.rx_drop), "ic44 %#x" % r.p.ic(44))
    pcs = collections.Counter()
    for _ in range(200): step(0.0005); pcs[c.s.pc & ~0xF] += 1
    log("DIAG pcs", [(hex(a), n) for a, n in pcs.most_common(8)])
    log("DIAG FCN0 rx buffers", [(m, hex(b["id"]), hex(b["strb"]), hex(b["ctl"])) for m, b in enumerate(fc.mb) if (b["strb"] >> 3) & 0xF][:12])
if not (rsp and rsp[0] == 0x50):
    diag("after 10 02"); rsp2 = request([0x3E, 0x00]); diag("after 3E")
if rsp and rsp[0] == 0x50:
    log("NOTE ISOTP max frame for 36: data 512 + 2"); hdr = None
    rsp = request([0x31, 0x01, 0xFF, 0x00], timeout=60.0)
    if rsp and rsp[:4] == bytes([0x71, 1, 0xFF, 0]):
        if not A.skip_2e:
            kk = bytes(KEYS) if not A.wrong_keys else bytes([KEYS[0] ^ 0x5A, KEYS[1], KEYS[2]])
            rsp = request(bytes([0x2E, 0xF1, 0x01]) + kk)
        rsp = request(bytes([0x34, 0x00, 0x44]) + struct.pack(">II", START, LEN))
        if rsp and rsp[0] == 0x74:
            lfi = rsp[1] >> 4; maxlen = int.from_bytes(rsp[2:2 + lfi], "big"); blk = maxlen - 2
            log("NOTE 74 maxNumberOfBlockLength %d -> %d data bytes per 36" % (maxlen, blk))
            for i in range(0, LEN, blk):
                if A.interrupt is not None and blocks >= A.interrupt:
                    log("POWER LOSS after %d TransferData blocks" % blocks); result = "interrupted"; break
                seq = (blocks + 1) & 0xFF
                rsp = request(bytes([0x36, seq]) + ENC[i:i + blk], timeout=A.block_timeout, quiet=blocks % 64 != 0)
                for k in range(A.retry):
                    if rsp and rsp[:2] == bytes([0x76, seq]): break
                    RETRIES.append((blocks + 1, round(tl(), 3), rsp and rsp.hex())); log("RETRY block %d (same seq %02x), previous answer %s" % (blocks + 1, seq, rsp and rsp.hex()))
                    rsp = request(bytes([0x36, seq]) + ENC[i:i + blk], timeout=A.block_timeout, quiet=True)
                if not rsp or rsp[:2] != bytes([0x76, seq]):
                    log("36 block %d failed: %s" % (blocks + 1, rsp and rsp.hex())); result = "36 failed"
                    for cy, cid_, ext_, d_, m_ in fc.tx_log:
                        if ext_ and cid_ == RSP and (cy - r.c0) / 80e6 > tl() - 5.3: RING.append((round((cy - r.c0) / 80e6, 5), 'E<', bytes(d_).hex()))
                    for x in sorted(RING)[-110:]: log("FRAME", *x)
                    log("FAIL STATE hist_ovf %s rx_hist %s diag bufs %s" % (getattr(fc, "hist_ovf", 0), list(fc.rx_hist),
                        [(m, hex(b["id"]), hex(b["ctl"]), b["d"].hex()) for m, b in enumerate(fc.mb[:4])]))
                    diag("36 fail")
                    log("FAIL STATE loader aa00 len %d sid %02x fac11 %d fb062 blocks %d" % (c.read(0xfedfaa00, 2), c.read(0xfedfaa02, 1), c.read(0xfedfac11, 1), c.read(0xfedfb062, 2)))
                    break
                blocks += 1
            else:
                rsp = request([0x37])
                rsp = request([0x31, 0x01, 0xFF, 0x01], timeout=30.0)
                result = "validated" if rsp and rsp[:4] == bytes([0x71, 1, 0xFF, 1]) else "validate failed"
                if not A.no_reset:
                    rsp = request([0x11, 0x01])
                    t0 = tl()
                    while tl() < t0 + 0.2: step(0.001)
log("OVERWRITES first 30:", OVW[:30]); log("OVERWRITE ids:", collections.Counter(o[1] for o in OVW))
log("RETRIES", len(RETRIES), RETRIES[:20])
log("RESULT", result, "blocks", blocks, "wall %.0f s" % (time.time() - t_wall))
flash = bytes(FLASH[0:0x60000])
log("FCL calls", dict(fcl.calls), "violations", fcl.viol[:5], "| CAN rx overwrites", getattr(fc, "overwrites", 0), "drops", fc.rx_drop)
log("flash == boot + app payload:", flash == EXPECT, "| app markers 0x10000=%02x 0x5FFFF=%02x" % (flash[0x10000], flash[0x5FFFF]),
    "| LE32 sum app 0x10000-0x5FF00 = %08x" % (sum(struct.unpack_from("<%dI" % (0x4FF00 // 4), flash, 0x10000)) & 0xFFFFFFFF))
if flash != EXPECT:
    d = [i for i in range(0x60000) if flash[i] != EXPECT[i]]; log("differs at", len(d), "bytes, first", [hex(x) for x in d[:8]], "last", hex(d[-1]))
log("boot area unchanged:", flash[:0x10000] == START_IMG[:0x10000])
out = A.out or paths.out("flash_out", "%s_%s" % (CAR, os.path.basename(A.app).replace(".bin", "") + ("_int%d" % A.interrupt if A.interrupt is not None else "")))
os.makedirs(os.path.dirname(out), exist_ok=True)
open(out + ".flash.bin", "wb").write(flash); open(out + ".log", "w").write("\n".join(LOG) + "\n")
print("wrote", out + ".flash.bin", hashlib.sha256(flash).hexdigest()[:16])
