"""K-line data-list poller: plays a scan tool against the emulated EPS. Boots the app on the bench (benchrun), sends the Honda
K-line wake-up (P6.5 low 70 ms) and the fast-init frame, then reads each data-list table with the table-read request
`C4 05 71 <table> <cks>` (frame type 0xC4, command 0x71; byte sum of a frame = 0) and prints the replies `04 <len> 71 <table> <bytes> <cks>`.
Each reply byte is one RAM byte from the table's address list in YOUR image (16-bit values high byte first).
The table numbers below are the ones the 9th-gen Accord EPS app answers; gated tables reply with an empty body while their flag is 0.
usage: python3 kline_datalist.py [ANGLE]   env: REPS (3), WAKE (1), END (ms), EE, KPH; ANGLE=1 sweeps an angle target on 0xE4"""
import os, sys, struct, math, collections
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
ANGLE = len(sys.argv) > 1 and sys.argv[1] == '1'; os.environ.setdefault('KPH', '0')
import benchrun, irq, can_rx, lkas_serial as ls
can_rx.MAILBOX[0xE4] = 31
m = benchrun.setup(os.environ.get('EE', 'ee_cfg003_cal.bin'), float(os.environ['KPH'])); c = m['c']
CHAR = int(10 / 10400 * irq.CPU_HZ); RX = 0x3FFFA16                  # UARTA1 RX data register, vector 95; single-wire K-line echo
class KLine:
    def __init__(s): s.q = []; s.next = 0; s.rx = []; c._kline = s
    def send(s, b): s.q += list(b)
    def on_tx(s, v): s.rx.append(v & 0xFF); s.q.insert(0, v & 0xFF)
    def poll(s):
        if s.q and c.s.cycles >= s.next:
            c._regs[RX] = s.q.pop(0); c._regs[irq.IC(95)] = c._regs.get(irq.IC(95), 0x47) | 0x80; s.next = c.s.cycles + CHAR
K = KLine()
def frame(*b): b = list(b); return bytes(b + [(-sum(b)) & 0xFF])
TABLES = [0x12, 0x13, 0x16, 0x1A, 0x1D, 0x1E, 0x1F, 0x20, 0x24, 0x27, 0x28, 0x29, 0x36, 0x37, 0x78, 0x7B, 0x7D, 0x7E, 0x80, 0x81, 0x82, 0x83, 0x84]
WAKE = int(os.environ.get('WAKE', '1')); t = 4400 if WAKE else 3000
SEQ = [(4000, frame(0xFE, 0x04, 0xA1))] if WAKE else []; sched = []
for rep in range(int(os.environ.get('REPS', '3'))):
    for tb in TABLES: sched.append((t, tb)); t += 60
SEQ += [(at, frame(0xC4, 0x05, 0x71, tb)) for at, tb in sched]
marks = {}; faults = []
c.set_stops([0x12C0C, 0x16314])                                       # fault log / shutdown in the 9th-gen app (see faults.py)
for ms in range(max(t + 200, int(os.environ.get('END', '0')))):
    can_rx.tick(m['RX'], ms, m['TBL'])
    if ANGLE and ms >= 1000 and ms % 10 == 0:
        kind = 0x0D if ms < 2000 else 0x4C; tgt = 0 if ms < 2000 else 60 * math.sin((ms - 2000) / 800.0)
        tt = int(round(-10 * tgt)) & 0xFFFF; m['RX'].push(0xE4, bytes([tt >> 8, tt & 0xFF, kind, 0, 0]))
    if ms >= 80 and ms % 10 == 0: m['L'].send(ls.frame(0, request=0))
    ps = getattr(c, '_pstage', None)
    if ps is not None and WAKE: ps.scs = 1 if 3800 <= ms < 3870 else 0
    for at, fr in SEQ:
        if ms == at: marks[at] = len(K.rx); K.send(fr)
    for q in range(4):
        K.poll(); st = irq.run(c, irq.MS // 4)
        while st == 1:
            faults.append((hex(c.s.r[6] & 0xff) if c.s.pc == 0x12C0C else 'SHUTDOWN', ms))
            c.s.status = 0; c.step(); st = irq.run(c, 1)
rx = bytes(K.rx); res = collections.defaultdict(list)
for i, (at, tb) in enumerate(sched):
    a = marks.get(at, 0); b = marks.get(sched[i + 1][0], len(rx)) if i + 1 < len(sched) else len(rx)
    seg = rx[a:b]; req = frame(0xC4, 0x05, 0x71, tb); res[tb].append(seg[len(req):] if seg.startswith(req) else seg)
print('faults', faults[:6])
for tb in TABLES: print('table %02x:' % tb, ' | '.join(x.hex(' ') for x in res[tb]))
