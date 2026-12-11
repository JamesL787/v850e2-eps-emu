"""Closed-loop replay of a T2F route LKAS window on the full bench (12-02).
usage: python3 replay.py A [WIN=400] [OUT=file.json]   A = start index into $A9G_ROUTE_FIT/fit_grid.npz (100 Hz)
$A9G_ROUTE_FIT = YOUR drive, resampled to 100 Hz: fit_grid.npz (arrays v, lkas, ang, rate, tq) + plant_fit.json (params, ang0).
Bench env: see README. Boot + engage at LKAS 0, then from PRE ms the car's LKAS request at the window
start; at START ms the plant is moved to the car's angle/rate at the window start (rotor angle kept continuous via th_e0) and the
logged 0x20B b4-6 field is fed AS-IS every 10 ms (+-1 dither against the frozen-request fault 0x39), car speed into the plant each ms
(CAN speed fixed at the window mean). Records bench angle (thm + ang0, = 0x156 deg), 0x18E, 0x5656, 0x5644 every 10 ms."""
import sys, os, json, math, struct
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); os.chdir(HERE); sys.path.insert(0, HERE)
A = int(sys.argv[1]); WIN = int(os.environ.get('WIN', '400'))
import _paths
RA = _paths.need('A9G_ROUTE_FIT')
z = np.load(os.path.join(RA, 'fit_grid.npz')); fit = json.load(open(os.path.join(RA, 'plant_fit.json'))); ANG0 = fit['ang0']
sl = slice(A, A + WIN); v = z['v'][sl]; lk = z['lkas'][sl].astype(int); ang = z['ang'][sl].copy(); rate = z['rate'][sl].copy(); tqd = z['tq'][sl].copy()
if os.environ.get('CONST_LK'): lk = np.full(WIN, int(os.environ['CONST_LK']))          # synthetic: constant request
if os.environ.get('ANG_START'): ang[:] = float(os.environ['ANG_START']); rate[:] = 0.0  # synthetic: start angle, at rest
os.environ.setdefault('KPH', str(round(float(v.mean()) * 3.6, 1)))
os.environ.setdefault('ANG0', str(ANG0))            # 12-03: LIVE156 0x156 angle = plant + ANG0
import benchrun, irq, can_rx, lkas_serial as ls
m = benchrun.setup(os.environ.get('EE', 'ee_cfg003_cal.bin'), float(os.environ['KPH'])); c = m['c']; ST = m['ST']
G = lambda o: struct.unpack_from('<h', c._ram, 0x3FF4000 + o - 0x3FF0000)[0]
PRE, START = int(os.environ.get('PRE', '2600')), int(os.environ.get('START', '3000'))
TSOFF = float(os.environ.get('TSOFF', '0'))         # torque-sensor bias, raw ADC counts (car hands-off reply ~+270 vs bench ~-28: raw +384)
if TSOFF:
    _tw = ST.twist_raw; ST.twist_raw = lambda: _tw() + (TSOFF if c.s.cycles > START * irq.MS else 0.0)
if os.environ.get('P6LOG'):
    PS = m['PS']; _rp = PS.read_p6; P6C = {}
    def _rp6(base):
        v = _rp(base)
        if c.s.cycles > START * irq.MS and not (v & 0x10):
            p3 = c._regs.get(0x3FFF406, 0); key = ('down' if not PS.up() else 'lowside', p3 & 0x19)
            if key[0] == 'down': key = key + (min(99, (c.s.cycles - (PS.last or 0)) // 15750),)
            P6C[key] = P6C.get(key, 0) + 1
        return v
    PS.read_p6 = _rp6
    import atexit; atexit.register(lambda: print('P6.4 low reasons', sorted(P6C.items(), key=lambda x: -x[1])[:12]))
c.set_stops([0x12C0C, 0x16314]); faults = []; rec = []; last = [None]
def place(th, w):
    pl = ST.pl; d = th - pl.thm
    pl.thm = th; pl.thw = th; pl.wm = w; pl.ww = w; pl.anc = th; pl.mem = math.copysign(1.0, w) if w else 0.0
    pl.Ta = (pl.p['k0'] + pl.p['k2'] * v[0] ** 2) * th
    ST.th_e0 -= ST.E * math.radians(d)           # rotor electrical angle continuous (no resolver jump)
for ms in range(START + WIN * 10):
    k = (ms - START) // 10
    if ms == START: place(ang[0] - ANG0, float(rate[0]))
    if ms >= START: ST.v = float(v[min(k, WIN - 1)])
    if ms >= START and os.environ.get('DRVFEED') == '1':     # 12-03: car steeringTorque as the rim driver torque (quasi-static: twist ~ hand torque)
        ST.driver = benchrun.GAMMA * float(tqd[min(k, WIN - 1)]) / ST.p['g']
    can_rx.tick(m['RX'], ms, m['TBL'])
    if ms >= 80 and ms % 10 == 0:
        t = 0 if ms < PRE else int(lk[0] if ms < START else lk[k])
        if t and t == last[0]: t += 1 if (ms // 10) % 2 else -1      # never repeat a non-zero request (fault 0x39)
        last[0] = t; m['L'].send(ls.frame(0) if os.environ.get('LKOFF') == '1' else ls.engaged(t))   # LKOFF: LKAS not engaged (car lk_act 0)
    st = irq.run(c, irq.MS)
    while st == 1:
        faults.append((hex(c.s.r[6] & 0xff) if c.s.pc == 0x12C0C else 'SHUTDOWN', '%05x' % (c.s.r[31] - 4), ms))
        if c.s.pc == 0x16314: break
        c.s.status = 0; c.step(); st = irq.run(c, 1)
    if faults and faults[-1][0] == 'SHUTDOWN': break
    if ms >= START and ms % 10 == 9:
        rec.append((round(ST.pl.thm + ANG0, 3), benchrun.f18e(c), G(0x5656), G(0x5644), c._ram[0x3FF4000 + 0x6d9e - 0x3FF0000], G(0x6d90), G(0x581c), G(0x5654), G(0x581a), G(0x5d02), G(0x5cda), G(0x5cd8), G(0x5662), G(0x579e)))
out = dict(A=A, WIN=WIN, kph=float(os.environ['KPH']), faults=faults, bench=rec)
json.dump(out, open(os.environ.get('OUT', 'replay_%d.json' % A), 'w'))
r = np.array([x[0] for x in rec]); n = len(r)
print(A, 'kph', os.environ['KPH'], 'n', n, 'rms %.3f' % math.sqrt(np.mean((r - ang[:n]) ** 2)) if n else '', 'faults', faults[:4])
