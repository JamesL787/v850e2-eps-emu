"""unit test: V850E2M FPU subset in v850_core.c (encodings from Ghidra Float.sinc). python3 tva/test_fpu.py"""
import sys, os, struct, math
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "v850emu"))
import v850
def f2u(x): return struct.unpack('<I', struct.pack('<f', x))[0]
def u2f(v): return struct.unpack('<f', struct.pack('<I', v & 0xFFFFFFFF))[0]
def d2u(x): v = struct.unpack('<Q', struct.pack('<d', x))[0]; return v & 0xFFFFFFFF, v >> 32
def u2d(lo, hi): return struct.unpack('<d', struct.pack('<Q', lo | hi << 32))[0]
def F(reg2, reg1, reg3, sub11, fc=0):   # h1 = reg2<<11 | 0x3F<<5 | reg1 ; h2 = reg3<<11 | sub (bits 10:0)
    h1 = (reg2 << 11) | (0x3F << 5) | reg1; h2 = (reg3 << 11) | sub11 if not fc else ((fc & 15) << 11) | sub11
    return struct.pack('<HH', h1, h2)
def run(code, regs, fpsr=0):
    c = v850.CPU(strict=True); c.add_region(0, code + b'\x00\x00' * 8, readonly=True)
    for r, v in regs.items(): c.s.r[r] = v & 0xFFFFFFFF
    c.s.sr[6] = fpsr; c.s.pc = 0
    for _ in range(len(code) // 4): st = c.step(); assert st in (0, 2), c.status_str()
    return c
bad = 0
def chk(name, got, want):
    global bad
    ok = (got == want) or (isinstance(want, float) and (abs(got - want) <= 1e-6 * max(1, abs(want)) or (math.isnan(got) and math.isnan(want))))
    bad += not ok; print("%-28s %s  got %r want %r" % (name, "ok " if ok else "BAD", got, want))
a, b = 3.5, -1.25
for nm, sub, want in (("addf.s", 0x460, a + b), ("subf.s", 0x462, a - b), ("mulf.s", 0x464, a * b), ("divf.s", 0x46E, a / b),
                      ("maxf.s", 0x468, max(a, b)), ("minf.s", 0x46A, min(a, b))):
    c = run(F(6, 7, 8, sub), {6: f2u(a), 7: f2u(b)}); chk(nm + " r6 op r7", u2f(c.s.r[8]), want)   # reg3 = reg2 op reg1
c = run(F(6, 0, 8, 0x448), {6: f2u(b)}); chk("absf.s", u2f(c.s.r[8]), 1.25)
c = run(F(6, 1, 8, 0x448), {6: f2u(a)}); chk("negf.s", u2f(c.s.r[8]), -3.5)
c = run(F(6, 0, 8, 0x44E), {6: f2u(2.25)}); chk("sqrtf.s", u2f(c.s.r[8]), 1.5)
c = run(F(6, 0, 8, 0x442), {6: (-7) & 0xFFFFFFFF}); chk("cvtf.ws", u2f(c.s.r[8]), -7.0)
c = run(F(6, 0x10, 8, 0x442), {6: 0xFFFFFFFF}); chk("cvtf.uws", u2f(c.s.r[8]), 4294967296.0)
for nm, k, x, want in (("trncf.sw", 1, -2.7, -2), ("ceilf.sw", 2, -2.7, -2), ("floorf.sw", 3, -2.7, -3),
                       ("cvtf.sw RM=nearest", 4, 2.5, 2), ("cvtf.sw RM=nearest", 4, 3.5, 4), ("trncf.sw sat", 1, 3e9, 0x7FFFFFFF)):
    c = run(F(6, k, 8, 0x440), {6: f2u(x)}); g = c.s.r[8]; g = g - (1 << 32) if g >> 31 else g; chk(nm + " %g" % x, g, want)
c = run(F(6, 4, 8, 0x440), {6: f2u(2.5)}, fpsr=1 << 18); chk("cvtf.sw RM=zero 2.5", c.s.r[8], 2)
# CMPF.S fcond, reg2, reg1, cc0: bit = reg2 cond reg1; then CMOVF.S cc0: reg3 = cc ? reg1 : reg2
code = F(6, 7, 0, 0x420, fc=0xC) + F(6, 7, 9, 0x400)   # cmpf.s lt r6,r7,cc0 ; cmovf.s cc0,r6,r7,r9
c = run(code, {6: f2u(1.0), 7: f2u(2.0)}); chk("cmpf lt 1<2 -> cc0", (c.s.sr[6] >> 24) & 1, 1); chk("cmovf picks reg1", u2f(c.s.r[9]), 2.0)
c = run(code, {6: f2u(3.0), 7: f2u(2.0)}); chk("cmpf lt 3<2 -> cc0", (c.s.sr[6] >> 24) & 1, 0); chk("cmovf picks reg2", u2f(c.s.r[9]), 3.0)
c = run(F(6, 7, 0, 0x420 | (3 << 1), fc=0x2), {6: f2u(2.0), 7: f2u(2.0)}); chk("cmpf eq cc3", (c.s.sr[6] >> 27) & 1, 1)
c = run(F(6, 7, 0, 0x420, fc=0x2) + struct.pack('<HH', 0x07E0, 0x0400), {6: f2u(2.0), 7: f2u(2.0)}); chk("trfsr cc0 -> Z", c.psw & 1, 1)
lo, hi = d2u(1.5); lo2, hi2 = d2u(0.25)
c = run(F(6, 8, 10, 0x470), {6: lo, 7: hi, 8: lo2, 9: hi2}); chk("addf.d", u2d(c.s.r[10], c.s.r[11]), 1.75)
c = run(F(6, 8, 10, 0x474), {6: lo, 7: hi, 8: lo2, 9: hi2}); chk("mulf.d", u2d(c.s.r[10], c.s.r[11]), 0.375)
c = run(F(6, 2, 10, 0x452), {6: f2u(1.5)}); chk("cvtf.sd", u2d(c.s.r[10], c.s.r[11]), 1.5)
c = run(F(6, 3, 10, 0x452), {6: lo, 7: hi}); chk("cvtf.ds", u2f(c.s.r[10]), 1.5)
c = run(F(6, 1, 10, 0x450), {6: lo, 7: hi}); chk("trncf.dw", c.s.r[10], 1)
# MADDF.S r1,r2,r3,r4: reg4 = reg2*reg1 + reg3 ; h2 = reg3<<11 | 0x500 | W7<<7 | op<<5 | W4..1<<1
def MADD(reg2, reg1, reg3, reg4, op):
    return struct.pack('<HH', (reg2 << 11) | (0x3F << 5) | reg1, (reg3 << 11) | 0x500 | ((reg4 & 1) << 7) | (op << 5) | ((reg4 >> 1) << 1))
c = run(MADD(6, 7, 8, 13, 0), {6: f2u(2.0), 7: f2u(3.0), 8: f2u(0.5)}); chk("maddf.s ->r13", u2f(c.s.r[13]), 6.5)
c = run(MADD(6, 7, 8, 12, 1), {6: f2u(2.0), 7: f2u(3.0), 8: f2u(0.5)}); chk("msubf.s ->r12", u2f(c.s.r[12]), 5.5)
c = run(MADD(6, 7, 8, 13, 2), {6: f2u(2.0), 7: f2u(3.0), 8: f2u(0.5)}); chk("nmaddf.s", u2f(c.s.r[13]), -6.5)
assert MADD(12, 12, 15, 13, 0) == bytes.fromhex("ec678c7d"), MADD(12, 12, 15, 13, 0).hex()   # image 0x6ADE0 (Ghidra: maddf.s r12,r12,r15,r13)
print("FPU unit test:", "PASS" if not bad else "%d BAD" % bad); sys.exit(1 if bad else 0)
