/* V850E2S CPU core (Renesas V850E2/Fx4-L EPS, Pilot TG7 / Ridgeline T6Z) — 2026-11-17.
 *
 * Reference: R01US0037EJ0100 V850E2S User's Manual: Architecture (ref/V850E2S_architecture.pdf), opcode map App. B.
 * Strict by default: an undecodable opcode, an unmapped access with no peripheral claim, or an undefined-result case
 * (division by zero) stops the core with a status instead of guessing.
 *
 * Memory: little-endian. Regions (RAM/ROM buffers) first, then the host peripheral callback.
 * Interrupts: the host raises an EI-level request (code, handler address); accepted when PSW.ID==0 && PSW.NP==0.
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

typedef uint32_t u32; typedef int32_t s32; typedef uint64_t u64; typedef int64_t s64;
typedef uint16_t u16; typedef int16_t s16; typedef uint8_t u8;

enum { ST_OK = 0, ST_STOP_PC, ST_MAXSTEPS, ST_UNMAPPED, ST_ROMWRITE, ST_ILLEGAL, ST_DIV0, ST_HALT, ST_HOSTSTOP,
       ST_TRAP, ST_UNIMPL, ST_IRQ, ST_CYCLES, ST_WATCH, ST_EIRET };

/* system register numbers (main bank) */
enum { SR_EIPC = 0, SR_EIPSW, SR_FEPC, SR_FEPSW, SR_ECR, SR_PSW, SR_SCCFG = 11, SR_SCBP, SR_EIIC, SR_FEIC, SR_DBIC,
       SR_CTPC, SR_CTPSW, SR_DBPC, SR_DBPSW, SR_CTBP, SR_DIR, SR_EIWR = 28, SR_FEWR, SR_DBWR, SR_BSEL };
#define PSW_Z 1u
#define PSW_S 2u
#define PSW_OV 4u
#define PSW_CY 8u
#define PSW_SAT 16u
#define PSW_ID 32u
#define PSW_EP 64u
#define PSW_NP 128u

typedef struct {
    u32 r[32]; u32 pc; u32 sr[32];          /* sr[SR_PSW] is the PSW */
    u64 cycles, steps; u32 status, fault_addr, fault_pc, last_op, last_op2;
    u32 strict; u32 sysreg_bank_writes;
    char msg[160];
    u32 eiret_n;                         /* EIRET/RETI-from-EI count (INTC in-service tracking) */
} State;

typedef u32 (*periph_cb)(void *user, u32 addr, int size, int is_write, u32 val, int *ok);
typedef struct { u32 base, size; u8 *p; int ro; u8 *trap; } Region;   /* trap: per-byte 1=read 2=write -> host callback (MMIO window) */

typedef struct {
    State s;
    Region reg[16]; int nreg;
    periph_cb cb; void *user;
    u32 stops[64]; int nstops;
    u32 zc[128][2]; int nzc;             /* zero-cycle PC spans [lo, hi): instructions there add no cycles (build proofs) */
    /* pending EI-level interrupt */
    int irq_pending; u32 irq_code, irq_addr; int irq_stop;
    /* write log (addr,size,val) for differential tests */
    int wlog_on; u32 wlog[3 * 4096]; int wlog_n;
    u32 rl_lo, rl_hi; int rl_on; u32 rl_key[2 * 65536], rl_cnt[65536]; u64 rl_total; /* read watch [lo,hi): unique (pc,addr) -> count */
    u64 cycle_limit;                     /* 0 = none; run() returns ST_CYCLES when cycles >= limit */
    u32 ww_lo, ww_hi, ww_pc, ww_addr, ww_val; int ww_on, ww_hit;   /* write watchpoint [lo,hi) */
    u32 dma_base, dma_stride; u32 dma_count[16];                   /* MMIO trap mode 8: DMA channel register layout */
    /* stress knobs (all off = bit-identical): slowdown = extra slow_num/1024 cycles per instruction cycle (timers keep
       the real clock); PC sampler every samp_period cycles -> (pc, in-service interrupt code or 0); interrupt nesting
       stack (accept pushes the code, EIRET from an interrupt pops); stack low-water of r3 */
    u32 slow_num, slow_acc; int sp_track; u32 sp_min;
    u64 samp_period, samp_next; u32 *samp_buf; u32 samp_cap, samp_n;
    u32 isr_stack[32]; int isr_depth;
    /* INTC + timer engine in C (v850_ci_enable; mirrors periph.py irq_offer/irq_accepted/_eiret_sync/update exactly).
       IC registers live in the MMIO window at 0xFFFF6000 (16-bit, bit12 RF, bit7 MK, bits2:0 priority). */
    int ci_on; u8 *icb; u32 ci_cmor;                /* icb -> IC0 in the window buffer; ci_cmor = TAUB CMOR0 address */
    int offered; u8 isr_pri[64]; int isr_n;
    u32 irq_cnt[256], irq_missed[256], lat_max[256], dur_max[256], dur_n[256]; u64 lat_sum[256], dur_sum[256];
    u64 raised_at[256]; u8 raised_ok[256];
    u32 open_ch[64]; u64 open_t0[64]; int open_n;
    struct { int on, master; u64 t0, period, k; } taub[16];
    struct { int on; u64 next, period, pend; } tauj[4];
    struct { int on, irq; u64 t0, cmp, k; } tim[2];
    struct { u64 at; int ch; } ev[32]; int nev;
    int taub_irq0, tauj_irq0, irq87_half; u64 next_due; int due_dirty;
    /* exception handler address switching (V850E2S manual 2.4, banks EHSW0 0x10 / EHSW1 0x11; 2026-11-24 for the boot
       loader, which moves its vectors to RAM 0xFEDFC000): handler = eh_base + offset; eh_cfg bit0 RINT = all INTn -> INT0 */
    u32 sw_ctl, sw_cfg, sw_base, eh_cfg, eh_base;
    /* opt-in (TVA, v850_set_xbanks): storage for system-register banks other than 0 / 0x10 / 0x11 (BSEL = group<<8 |
       bank; e.g. 0x1001 = processor protection). Off = old behaviour (those accesses hit the main bank). */
    int xbanks_on, xbank_n; u32 xbank_sel[16]; u32 xbank[16][28];
} CPU;

#define S (c->s)
#define R(n) (S.r[(n)])
#define PSW (S.sr[SR_PSW])

static void wr(CPU *c, int n, u32 v) { if (n) S.r[n] = v; }

/* ------------------------------------------------------------------ memory */
static Region *find(CPU *c, u32 a, int n) {
    for (int i = 0; i < c->nreg; i++) {
        Region *g = &c->reg[i];
        if (a - g->base < g->size && a - g->base + (u32)n <= g->size) return g;
    }
    return 0;
}
void v850_dma_transfer(CPU *c, int ch);
static u32 rd(CPU *c, u32 a, int n);
/* ---- V850E2M FPU (TVA). Encodings + operand order from Ghidra V850 Float.sinc; FPSR = sr6 (CC7..0 = bits 31..24,
   RM = bits 19:18: 0 nearest, 1 zero, 2 +inf, 3 -inf). Arithmetic uses host IEEE single/double with round-to-nearest;
   a non-zero RM is honoured by the float->int conversions (CVTF) only. Doubles: even register = low word. */
static float f_of(u32 v) { float f; memcpy(&f, &v, 4); return f; }
static u32 u_of(float f) { u32 v; memcpy(&v, &f, 4); return v; }
static double d_of(u32 lo, u32 hi) { u64 v = ((u64)hi << 32) | lo; double d; memcpy(&d, &v, 8); return d; }
static u64 ud_of(double d) { u64 v; memcpy(&v, &d, 8); return v; }
static double rnd(double x, int mode) {          /* 0 nearest-even, 1 trunc, 2 ceil, 3 floor */
    switch (mode) { case 1: return trunc(x); case 2: return ceil(x); case 3: return floor(x); default: return nearbyint(x); }
}
static u32 f2w(double x, int mode, int uns) {
    if (isnan(x)) return uns ? 0xFFFFFFFFu : 0x7FFFFFFFu;
    x = rnd(x, mode);
    if (uns) { if (x <= 0) return 0; if (x >= 4294967295.0) return 0xFFFFFFFFu; return (u32)x; }
    if (x >= 2147483647.0) return 0x7FFFFFFFu; if (x <= -2147483648.0) return 0x80000000u; return (u32)(s32)x;
}
static u64 f2l(double x, int mode, int uns) {
    if (isnan(x)) return uns ? ~0ull : 0x7FFFFFFFFFFFFFFFull;
    x = rnd(x, mode);
    if (uns) { if (x <= 0) return 0; if (x >= 18446744073709551615.0) return ~0ull; return (u64)x; }
    if (x >= 9223372036854775807.0) return 0x7FFFFFFFFFFFFFFFull; if (x <= -9223372036854775808.0) return 0x8000000000000000ull;
    return (u64)(s64)x;
}
static u32 *xbank(CPU *c, u32 sel) {
    for (int i = 0; i < c->xbank_n; i++) if (c->xbank_sel[i] == sel) return c->xbank[i];
    if (c->xbank_n >= 16) return 0;
    c->xbank_sel[c->xbank_n] = sel; return c->xbank[c->xbank_n++];
}
static void wm(CPU *c, u32 a, int n, u32 v);
static void ci_icwrite(CPU *c, u32 a, int n, u32 v, u8 *p);
static void ci_imrwrite(CPU *c, u32 a, int n, u32 v, u8 *p);
static void ci_masters(CPU *c);
static u32 rd(CPU *c, u32 a, int n) {
    if (c->rl_on && a < c->rl_hi && a + (u32)n > c->rl_lo) {
        u32 h = ((S.pc * 2654435761u) ^ (a * 40503u)) & 65535; c->rl_total++;
        for (int i = 0; i < 65536; i++, h = (h + 1) & 65535) {
            if (c->rl_cnt[h] == 0) { c->rl_key[2 * h] = S.pc; c->rl_key[2 * h + 1] = a; c->rl_cnt[h] = 1; break; }
            if (c->rl_key[2 * h] == S.pc && c->rl_key[2 * h + 1] == a) { c->rl_cnt[h]++; break; }
        }
    }
    Region *g = find(c, a, n);
    if (g && g->trap && (g->trap[a - g->base] & 1) && c->cb) { int ok = 0; u32 v = c->cb(c->user, a, n, 0, 0, &ok); if (ok) return v; }
    if (g) { u8 *p = g->p + (a - g->base); u32 v = p[0]; if (n > 1) v |= (u32)p[1] << 8;
             if (n > 2) v |= (u32)p[2] << 16 | (u32)p[3] << 24; return v; }
    if (c->cb) { int ok = 0; u32 v = c->cb(c->user, a, n, 0, 0, &ok); if (ok) return v; }
    if (!S.status) { S.status = ST_UNMAPPED; S.fault_addr = a; snprintf(S.msg, sizeof S.msg, "read%d %08x", n, a); }
    return 0;
}
static void wm(CPU *c, u32 a, int n, u32 v) {
    if (c->ww_on && a < c->ww_hi && a + (u32)n > c->ww_lo && !c->ww_hit) { c->ww_hit = 1; c->ww_pc = S.pc; c->ww_addr = a; c->ww_val = v; }
    if (c->wlog_on && c->wlog_n < 4096) { c->wlog[3 * c->wlog_n] = a; c->wlog[3 * c->wlog_n + 1] = n;
                                          c->wlog[3 * c->wlog_n + 2] = v; c->wlog_n++; }
    Region *g = find(c, a, n);
    if (g && g->trap && (g->trap[a - g->base] & 112) && c->ci_on) {
        u8 t = g->trap[a - g->base]; u8 *p = g->p + (a - g->base);
        if (t & 16) { ci_icwrite(c, a, n, v, p); return; }
        if (t & 32) { ci_imrwrite(c, a, n, v, p); return; }
        p[0] = v; if (n > 1) p[1] = v >> 8; if (n > 2) { p[2] = v >> 16; p[3] = v >> 24; }
        ci_masters(c); c->due_dirty = 1; return;                                   /* t & 64: CMOR */
    }
    if (g && g->trap && (g->trap[a - g->base] & 12)) {
        u8 t = g->trap[a - g->base]; u8 *p = g->p + (a - g->base);
        if ((t & 4) && !(a & 3)) v &= ~1u;                         /* PWM duty: bit 0 not implemented */
        p[0] = v; if (n > 1) p[1] = v >> 8; if (n > 2) { p[2] = v >> 16; p[3] = v >> 24; }
        if ((t & 8) && (v & 3) == 3) v850_dma_transfer(c, (int)((a - c->dma_base) / c->dma_stride));
        return;
    }
    if (g && g->trap && (g->trap[a - g->base] & 2) && c->cb) { int ok = 0; c->cb(c->user, a, n, 1, v, &ok); if (ok) return; }
    if (g) {
        if (g->ro) { if (!S.status) { S.status = ST_ROMWRITE; S.fault_addr = a; } return; }
        u8 *p = g->p + (a - g->base); p[0] = v; if (n > 1) p[1] = v >> 8; if (n > 2) { p[2] = v >> 16; p[3] = v >> 24; }
        return;
    }
    if (c->cb) { int ok = 0; c->cb(c->user, a, n, 1, v, &ok); if (ok) return; }
    if (!S.status) { S.status = ST_UNMAPPED; S.fault_addr = a; snprintf(S.msg, sizeof S.msg, "write%d %08x=%x", n, a, v); }
}
static u16 fetch16(CPU *c, u32 a) { return (u16)rd(c, a, 2); }

/* ------------------------------------------------------------------ INTC + timers (cintc) */
static inline u32 icv(CPU *c, int ch) { return c->icb[2 * ch] | (u32)c->icb[2 * ch + 1] << 8; }
static inline void icw(CPU *c, int ch, u32 v) { c->icb[2 * ch] = v; c->icb[2 * ch + 1] = v >> 8; }
void v850_dma_transfer(CPU *c, int ch);
static void ci_arbitrate(CPU *c) {                 /* periph.irq_offer: min priority, then lowest channel; beat in-service */
    int best = -1; u32 bp = 8, minp = 8;
    for (int i = 0; i < c->isr_n; i++) if (c->isr_pri[i] < minp) minp = c->isr_pri[i];
    for (int ch = 0; ch < 256; ch++) {
        u32 v = icv(c, ch);
        if (!(v & 0x1000) || (v & 0x80)) continue;
        u32 pri = v & 7;
        if (c->isr_n && pri >= minp) continue;
        if (best < 0 || pri < bp) { best = ch; bp = pri; }
    }
    if (best < 0) { if (c->offered >= 0) { c->irq_pending = 0; c->offered = -1; } return; }
    if (c->offered != best) { c->irq_pending = 1; c->irq_code = c->irq_addr = 0x80 + 0x10 * (u32)best; c->offered = best; }
}
static void ci_raise(CPU *c, int ch) {             /* periph.raise_irq (+ stats for unmasked channels) */
    u32 v = icv(c, ch);
    if (!(v & 0x80)) { if (v & 0x1000) c->irq_missed[ch]++; else { c->raised_at[ch] = S.cycles; c->raised_ok[ch] = 1; } }
    icw(c, ch, v | 0x1000);
}
static void ci_due(CPU *c) {                       /* earliest timer/event time (= periph._next_event without the masked skip) */
    u64 b = ~0ull;
    for (int i = 0; i < 2; i++) if (c->tim[i].on && c->tim[i].irq >= 0) { u64 t = c->tim[i].t0 + (c->tim[i].k + 1) * (c->tim[i].cmp + 1); if (t < b) b = t; }
    for (int m = 0; m < 16; m++) if (c->taub[m].on && (c->taub[m].master || m == 0 || !c->taub[m - 1].on)) {
        u64 t = c->taub[m].t0 + (c->taub[m].k + 1) * c->taub[m].period; if (t < b) b = t; }
    for (int m = 0; m < 4; m++) if (c->tauj[m].on && c->tauj[m].next < b) b = c->tauj[m].next;
    for (int i = 0; i < c->nev; i++) if (c->ev[i].at < b) b = c->ev[i].at;
    c->next_due = b; c->due_dirty = 0;
}
static void ci_masters(CPU *c) { for (int m = 0; m < 16; m++) c->taub[m].master = (rd(c, c->ci_cmor + 4 * m, 2) >> 11) & 1; }
static void dma_hw(CPU *c, u32 factor) {           /* periph.dma_hw */
    for (int ch = 0; ch < 8; ch++) {
        u32 tf = rd(c, 0xFFFF7B00 + 2 * ch, 2);
        if ((tf & 0x8000) && (tf & 0xFF) == factor && (rd(c, c->dma_base + c->dma_stride * ch + 0x2A, 1) & 1)) v850_dma_transfer(c, ch);
    }
}
static int ci_timers(CPU *c) {                     /* periph._update order: (periodic), TAUJ, events, 0xFFFFC000 timers, TAUB */
    u64 now = S.cycles; int fired = 0;
    if (c->due_dirty) ci_due(c);
    if (now < c->next_due) return 0;
    for (int m = 0; m < 4; m++) if (c->tauj[m].on)
        while (now >= c->tauj[m].next) {
            ci_raise(c, c->tauj_irq0 + m); fired = 1;
            if (m == 0 && c->irq87_half && c->nev < 32) { c->ev[c->nev].at = c->tauj[m].next + c->tauj[m].period / 2; c->ev[c->nev].ch = 87; c->nev++; }
            if (c->tauj[m].pend) { c->tauj[m].period = c->tauj[m].pend; c->tauj[m].pend = 0; }
            c->tauj[m].next += c->tauj[m].period;
        }
    for (int i = 0; i < c->nev; ) {
        if (c->ev[i].at <= now) {
            int ch = c->ev[i].ch; for (int j = i; j < c->nev - 1; j++) c->ev[j] = c->ev[j + 1]; c->nev--;
            if (ch == 87) dma_hw(c, 0x14);
            ci_raise(c, ch); fired = 1;
        } else i++;
    }
    for (int i = 0; i < 2; i++) if (c->tim[i].on && c->tim[i].irq >= 0) {
        u64 k = (now - c->tim[i].t0) / (c->tim[i].cmp + 1);
        if (k > c->tim[i].k) { c->tim[i].k = k; ci_raise(c, c->tim[i].irq); fired = 1; }
    }
    for (int m = 0; m < 16; m++) {
        if (!c->taub[m].on) continue;
        if (!c->taub[m].master && m > 0 && c->taub[m - 1].on) continue;          /* slave: flagged with its master */
        u64 k = (now - c->taub[m].t0) / c->taub[m].period;
        if (k > c->taub[m].k) {
            c->taub[m].k = k; ci_raise(c, c->taub_irq0 + m); fired = 1;
            for (int s_ = m + 1; s_ < 16 && c->taub[s_].on && !c->taub[s_].master; s_++) ci_raise(c, c->taub_irq0 + s_);
        }
    }
    ci_due(c);
    return fired;
}
static void ci_eiret(CPU *c) {                     /* periph._eiret_sync (one EIRET) */
    if (c->isr_n) c->isr_n--;
    if (c->open_n) { c->open_n--; int ch = c->open_ch[c->open_n]; u64 d = S.cycles - c->open_t0[c->open_n];
                     c->dur_sum[ch] += d; if (d > c->dur_max[ch]) c->dur_max[ch] = (u32)d; c->dur_n[ch]++; }
}
static void ci_accept(CPU *c) {                    /* periph.irq_accepted */
    int ch = c->offered; c->offered = -1; if (ch < 0) return;
    u32 v = icv(c, ch) & ~0x1000u; icw(c, ch, v); if (c->isr_n < 64) c->isr_pri[c->isr_n++] = v & 7;
    c->irq_cnt[ch]++;
    if (c->raised_ok[ch]) { u64 l = S.cycles - c->raised_at[ch]; c->lat_sum[ch] += l; if (l > c->lat_max[ch]) c->lat_max[ch] = (u32)l; c->raised_ok[ch] = 0; }
    if (c->open_n < 64) { c->open_ch[c->open_n] = ch; c->open_t0[c->open_n] = S.cycles; c->open_n++; }
}
static void ci_post(CPU *c, u32 en) {              /* after each instruction: boot.run top-of-loop update() + irq_offer() */
    int ch = ci_timers(c);
    while (en != S.eiret_n) { en++; ci_eiret(c); ch = 1; }
    if (ch) ci_arbitrate(c);
}
static void ci_icwrite(CPU *c, u32 a, int n, u32 v, u8 *p) {   /* periph._ic write: store, mirror MK into IMR, arbitrate */
    p[0] = v; if (n > 1) p[1] = v >> 8; if (n > 2) { p[2] = v >> 16; p[3] = v >> 24; }
    int ch = (a - 0xFFFF6000) / 2; u32 mk = (icv(c, ch) >> 7) & 1;
    u8 *im = c->icb + 0x400 + 2 * (ch / 16); u32 w = im[0] | (u32)im[1] << 8;
    w = (w & ~(1u << (ch % 16))) | (mk << (ch % 16)); im[0] = w; im[1] = w >> 8;
    ci_arbitrate(c);
}
static void ci_imrwrite(CPU *c, u32 a, int n, u32 v, u8 *p) {  /* periph._imr write: store, push MK bits to IC, arbitrate */
    p[0] = v; if (n > 1) p[1] = v >> 8; if (n > 2) { p[2] = v >> 16; p[3] = v >> 24; }
    u32 base = (a - 0xFFFF6400) & ~1u; u8 *im = c->icb + 0x400 + base; u32 w = im[0] | (u32)im[1] << 8;
    for (int bit = 0; bit < 16; bit++) { int ch = (int)(base / 2) * 16 + bit; u32 cur = icv(c, ch);
        icw(c, ch, (cur & ~0x80u) | (((w >> bit) & 1) ? 0x80 : 0)); }
    ci_arbitrate(c);
}

/* DMA software-trigger transfer (same arithmetic as periph.dma_transfer): src +4, dst +0x14 (bit28 -> 0xE0000000
   alias), count +0x22, control +0x28: unit 4 if bit14 else 1; bits 5:4 src / 7:6 dst step 00 fixed 10 +unit 01 -unit.
   Memory accesses behave like v850_read/v850_write (status preserved, write log off). */
static u32 dphys(u32 x) { return (x & 0x10000000) ? (x | 0xE0000000) : x; }
void v850_dma_transfer(CPU *c, int ch) {
    u32 b = c->dma_base + c->dma_stride * (u32)ch, st = S.status; int wl = c->wlog_on; c->wlog_on = 0;
    u32 src = dphys(rd(c, b + 4, 4)), dst = dphys(rd(c, b + 0x14, 4)), cnt = rd(c, b + 0x22, 2), ctrl = rd(c, b + 0x28, 2);
    int unit = (ctrl & 0x4000) ? 4 : 1; int stp[4] = { 0, -unit, unit, 0 };
    int ds = stp[(ctrl >> 4) & 3], dd = stp[(ctrl >> 6) & 3];
    for (u32 i = 0; i < cnt; i++) { wm(c, dst, unit, rd(c, src, unit)); src += ds; dst += dd; }
    if (ch < 16) c->dma_count[ch]++;
    c->wlog_on = wl; S.status = st;
}

/* ------------------------------------------------------------------ flags */
static inline u32 sext(u32 v, int bits) { u32 m = 1u << (bits - 1); v &= (bits == 32) ? 0xffffffffu : ((1u << bits) - 1); return (v ^ m) - m; }
static void zs(CPU *c, u32 r) { PSW = (PSW & ~(PSW_Z | PSW_S)) | (r ? 0 : PSW_Z) | ((r >> 31) ? PSW_S : 0); }
static void setf(CPU *c, u32 bit, int on) { PSW = on ? (PSW | bit) : (PSW & ~bit); }
static u32 add_f(CPU *c, u32 a, u32 b) {
    u32 r = a + b; setf(c, PSW_CY, r < a); setf(c, PSW_OV, (~(a ^ b) & (a ^ r)) >> 31); zs(c, r); return r;
}
static u32 sub_f(CPU *c, u32 a, u32 b) {      /* a - b */
    u32 r = a - b; setf(c, PSW_CY, a < b); setf(c, PSW_OV, ((a ^ b) & (a ^ r)) >> 31); zs(c, r); return r;
}
static u32 logic_f(CPU *c, u32 r) { setf(c, PSW_OV, 0); zs(c, r); return r; }
static u32 sat_add(CPU *c, u32 a, u32 b) {
    u32 r = add_f(c, a, b);
    if (PSW & PSW_OV) { r = (a >> 31) ? 0x80000000u : 0x7fffffffu; PSW |= PSW_SAT; zs(c, r); }
    return r;
}
static u32 sat_sub(CPU *c, u32 a, u32 b) {    /* sat(a - b) */
    u32 r = sub_f(c, a, b);
    if (PSW & PSW_OV) { r = (a >> 31) ? 0x80000000u : 0x7fffffffu; PSW |= PSW_SAT; zs(c, r); }
    return r;
}
static int cond(CPU *c, int cc) {
    u32 p = PSW; int z = p & 1, s = (p >> 1) & 1, ov = (p >> 2) & 1, cy = (p >> 3) & 1, sat = (p >> 4) & 1, r;
    switch (cc & 7) {
        case 0: r = ov; break; case 1: r = cy; break; case 2: r = z; break; case 3: r = cy | z; break;
        case 4: r = s; break; case 5: r = 1; break; case 6: r = s ^ ov; break; default: r = (s ^ ov) | z; break;
    }
    if (cc == 0xD) return sat;                /* SA */
    if (cc == 0x5) return 1;                  /* T / BR */
    return (cc & 8) ? !r : r;
}
static u32 shr_f(CPU *c, u32 v, u32 n) { n &= 31; u32 cy = n ? (v >> (n - 1)) & 1 : 0; u32 r = n ? v >> n : v;
                                         setf(c, PSW_CY, cy); setf(c, PSW_OV, 0); zs(c, r); return r; }
static u32 sar_f(CPU *c, u32 v, u32 n) { n &= 31; u32 cy = n ? (v >> (n - 1)) & 1 : 0; u32 r = n ? (u32)((s32)v >> n) : v;
                                         setf(c, PSW_CY, cy); setf(c, PSW_OV, 0); zs(c, r); return r; }
static u32 shl_f(CPU *c, u32 v, u32 n) { n &= 31; u32 cy = n ? (v >> (32 - n)) & 1 : 0; u32 r = n ? v << n : v;
                                         setf(c, PSW_CY, cy); setf(c, PSW_OV, 0); zs(c, r); return r; }

/* ------------------------------------------------------------------ exceptions */
static void ei_exc(CPU *c, u32 ret, u32 code, u32 vec, int ep) {
    S.sr[SR_EIPC] = ret; S.sr[SR_EIPSW] = PSW; S.sr[SR_EIIC] = code;
    S.sr[SR_ECR] = (S.sr[SR_ECR] & 0xffff0000u) | (code & 0xffff);
    PSW |= PSW_ID; if (ep) PSW |= PSW_EP; else PSW &= ~PSW_EP; S.pc = c->eh_base + vec;
}
static void fe_exc(CPU *c, u32 ret, u32 code, u32 vec) {
    S.sr[SR_FEPC] = ret; S.sr[SR_FEPSW] = PSW; S.sr[SR_FEIC] = code;
    S.sr[SR_ECR] = (S.sr[SR_ECR] & 0xffffu) | (code << 16);
    PSW |= PSW_ID | PSW_EP | PSW_NP; S.pc = c->eh_base + vec;
}
static void illegal(CPU *c, u32 pc, u16 h1, u16 h2, const char *why) {
    S.status = ST_ILLEGAL; S.fault_pc = pc; snprintf(S.msg, sizeof S.msg, "%s %04x %04x @%08x", why, h1, h2, pc);
}

/* list12: bit -> register (manual PREPARE). Order of storage: r20 first at the highest address, ..., lp last. */
static const int L12_BIT[12] = { 27, 26, 25, 24, 31, 30, 29, 28, 23, 22, 0, 21 };   /* r20..r29, r30(ep), r31(lp) */
static const int L12_REG[12] = { 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31 };

/* ------------------------------------------------------------------ step */
static void step_inner(CPU *c);
static void step(CPU *c) {               /* zero-cycle spans (opt-in, 2026-11-19): a cave's own instructions cost nothing so
                                            a patched image can be compared cycle-exact with its parent; none set = unchanged */
    if (!c->nzc) { step_inner(c); return; }
    u32 pc0 = c->s.pc; u64 cy0 = c->s.cycles;
    step_inner(c);
    for (int k = 0; k < c->nzc; k++) if (pc0 >= c->zc[k][0] && pc0 < c->zc[k][1]) { c->s.cycles = cy0; break; }
}
static void step_inner(CPU *c) {
    u32 pc = S.pc; u16 h1 = fetch16(c, pc); u32 op6 = (h1 >> 5) & 0x3f, r1 = h1 & 31, r2 = h1 >> 11;
    u32 npc = pc + 2; u16 h2 = 0; S.last_op = h1; S.last_op2 = 0;
    if (S.status) return;
    S.cycles += 1;
#define NEED_H2() do { h2 = fetch16(c, pc + 2); S.last_op2 = h2; npc = pc + 4; } while (0)
    switch (op6) {
    case 0x00: if (r2) wr(c, r2, R(r1)); break;                       /* MOV / NOP / SYNCx */
    case 0x01: wr(c, r2, logic_f(c, ~R(r1))); break;                 /* NOT */
    case 0x02:
        if (!r2 && !r1) { fe_exc(c, pc, 0x60, 0x60); illegal(c, pc, h1, 0, "RIE"); return; }
        if (!r2) {                                                    /* SWITCH reg1 */
            u32 adr = npc + (R(r1) << 1); u32 off = sext(rd(c, adr, 2), 16) << 1; npc = npc + off; S.cycles += 3; break;
        }
        if (!r1) { u32 v = r2 & 15; fe_exc(c, npc, 0x30 + v, 0x30); return; }    /* FETRAP */
        {   /* DIVH reg1, reg2 (format I) */
            s32 d = (s32)(s16)R(r1); s32 n = (s32)R(r2);
            if (d == 0) { setf(c, PSW_OV, 1); if (S.strict) { S.status = ST_DIV0; S.fault_pc = pc; return; } break; }
            if (n == (s32)0x80000000 && d == -1) { setf(c, PSW_OV, 1); wr(c, r2, 0x80000000u); zs(c, 0x80000000u); break; }
            u32 q = (u32)(n / d); setf(c, PSW_OV, 0); wr(c, r2, q); zs(c, q); S.cycles += 34; break;
        }
    case 0x03:
        if (!r2) { npc = R(r1) & ~1u; S.cycles += 2; break; }          /* JMP [reg1] */
        if (h1 & 0x10) wr(c, r2, rd(c, R(30) + ((h1 & 0xf) << 1), 2)); /* SLD.HU */
        else wr(c, r2, rd(c, R(30) + (h1 & 0xf), 1));                 /* SLD.BU */
        break;
    case 0x04: if (!r2) wr(c, r1, R(r1) & 0xff); else wr(c, r2, sat_sub(c, R(r1), R(r2))); break;      /* ZXB / SATSUBR */
    case 0x05: if (!r2) wr(c, r1, sext(R(r1), 8)); else wr(c, r2, sat_sub(c, R(r2), R(r1))); break;    /* SXB / SATSUB */
    case 0x06: if (!r2) wr(c, r1, R(r1) & 0xffff); else wr(c, r2, sat_add(c, R(r2), R(r1))); break;    /* ZXH / SATADD */
    case 0x07: if (!r2) wr(c, r1, sext(R(r1), 16));                                                    /* SXH */
               else wr(c, r2, (u32)((s32)(s16)R(r2) * (s32)(s16)R(r1))); break;                        /* MULH */
    case 0x08: wr(c, r2, logic_f(c, R(r2) | R(r1))); break;
    case 0x09: wr(c, r2, logic_f(c, R(r2) ^ R(r1))); break;
    case 0x0A: wr(c, r2, logic_f(c, R(r2) & R(r1))); break;
    case 0x0B: logic_f(c, R(r2) & R(r1)); break;                                                      /* TST */
    case 0x0C: wr(c, r2, sub_f(c, R(r1), R(r2))); break;                                              /* SUBR */
    case 0x0D: wr(c, r2, sub_f(c, R(r2), R(r1))); break;                                              /* SUB */
    case 0x0E: wr(c, r2, add_f(c, R(r2), R(r1))); break;                                              /* ADD */
    case 0x0F: sub_f(c, R(r2), R(r1)); break;                                                         /* CMP */
    case 0x10: case 0x11:
        if (!r2) {                                                    /* CALLT imm6 */
            u32 imm6 = ((op6 & 1) << 5) | r1; u32 base = S.sr[SR_CTBP];
            S.sr[SR_CTPC] = npc; S.sr[SR_CTPSW] = PSW; npc = base + rd(c, base + (imm6 << 1), 2); S.cycles += 4; break;
        }
        if (op6 == 0x10) wr(c, r2, sext(r1, 5));                      /* MOV imm5 */
        else wr(c, r2, sat_add(c, R(r2), sext(r1, 5)));               /* SATADD imm5 */
        break;
    case 0x12: wr(c, r2, add_f(c, R(r2), sext(r1, 5))); break;        /* ADD imm5 */
    case 0x13: sub_f(c, R(r2), sext(r1, 5)); break;                   /* CMP imm5 */
    case 0x14: wr(c, r2, shr_f(c, R(r2), r1)); break;
    case 0x15: wr(c, r2, sar_f(c, R(r2), r1)); break;
    case 0x16: wr(c, r2, shl_f(c, R(r2), r1)); break;
    case 0x17:
        if (!r2) {                                                    /* JR/JARL disp32 (48-bit) */
            u32 lo = fetch16(c, pc + 2), hi = fetch16(c, pc + 4); u32 disp = lo | (hi << 16);
            S.last_op2 = lo; if (disp & 1) { illegal(c, pc, h1, lo, "jr32 odd"); return; }
            wr(c, r1, pc + 6); npc = pc + disp; S.cycles += 2; break;
        }
        wr(c, r2, (u32)((s32)(s16)R(r2) * (s32)sext(r1, 5))); break;  /* MULH imm5 */
    case 0x18: case 0x19: case 0x1A: case 0x1B: wr(c, r2, sext(rd(c, R(30) + (h1 & 0x7f), 1), 8)); break;   /* SLD.B */
    case 0x1C: case 0x1D: case 0x1E: case 0x1F: wm(c, R(30) + (h1 & 0x7f), 1, R(r2)); break;                /* SST.B */
    case 0x20: case 0x21: case 0x22: case 0x23: wr(c, r2, sext(rd(c, R(30) + ((h1 & 0x7f) << 1), 2), 16)); break; /* SLD.H */
    case 0x24: case 0x25: case 0x26: case 0x27: wm(c, R(30) + ((h1 & 0x7f) << 1), 2, R(r2)); break;         /* SST.H */
    case 0x28: case 0x29: case 0x2A: case 0x2B:
        if (h1 & 1) wm(c, R(30) + ((h1 & 0x7e) << 1), 4, R(r2)); else wr(c, r2, rd(c, R(30) + ((h1 & 0x7e) << 1), 4));
        break;
    case 0x2C: case 0x2D: case 0x2E: case 0x2F: {                     /* Bcond disp9 */
        u32 d = sext(((h1 >> 11) << 4) | (((h1 >> 4) & 7) << 1), 9);
        if (cond(c, h1 & 15)) { npc = pc + d; S.cycles += 1; }
        break; }
    case 0x30: NEED_H2(); wr(c, r2, add_f(c, R(r1), sext(h2, 16))); break;                          /* ADDI */
    case 0x31:
        if (!r2) { u32 lo = fetch16(c, pc + 2), hi = fetch16(c, pc + 4); S.last_op2 = lo; wr(c, r1, lo | hi << 16); npc = pc + 6; break; }
        NEED_H2(); wr(c, r2, R(r1) + sext(h2, 16)); break;                                          /* MOVEA */
    case 0x32: case 0x33:
        NEED_H2();
        if (!r2) {                                                    /* DISPOSE imm5, list12 [, reg1] */
            u32 imm5 = (h1 >> 1) & 31; u32 list = ((u32)h2 << 16) | (h1 & 1); u32 rj = h2 & 31;
            u32 sp = R(3) + (imm5 << 2);
            for (int i = 11; i >= 0; i--) if (list >> L12_BIT[i] & 1) { wr(c, L12_REG[i], rd(c, sp & ~3u, 4)); sp += 4; S.cycles += 1; }
            wr(c, 3, sp);
            if (rj) { npc = R(rj); S.cycles += 2; }          /* manual: PC <- GR[reg1] (no mask) */
            break;
        }
        if (op6 == 0x32) wr(c, r2, R(r1) + ((u32)h2 << 16));          /* MOVHI */
        else wr(c, r2, sat_sub(c, R(r1), sext(h2, 16)));             /* SATSUBI */
        break;
    case 0x34: NEED_H2(); wr(c, r2, logic_f(c, R(r1) | h2)); break;  /* ORI */
    case 0x35: NEED_H2(); wr(c, r2, logic_f(c, R(r1) ^ h2)); break;  /* XORI */
    case 0x36: NEED_H2(); wr(c, r2, logic_f(c, R(r1) & h2)); break;  /* ANDI */
    case 0x37:
        if (!r2) { u32 lo = fetch16(c, pc + 2), hi = fetch16(c, pc + 4); S.last_op2 = lo;              /* JMP disp32[reg1] */
                   npc = (R(r1) + (lo | hi << 16)) & ~1u; S.cycles += 2; break; }
        NEED_H2(); wr(c, r2, (u32)((s32)(s16)R(r1) * (s32)(s16)h2)); break;                         /* MULHI */
    case 0x38: NEED_H2(); wr(c, r2, sext(rd(c, R(r1) + sext(h2, 16), 1), 8)); break;                 /* LD.B */
    case 0x39: NEED_H2(); { u32 a = R(r1) + sext(h2 & ~1u, 16);
               if (h2 & 1) wr(c, r2, rd(c, a, 4)); else wr(c, r2, sext(rd(c, a, 2), 16)); } break;  /* LD.W / LD.H */
    case 0x3A: NEED_H2(); wm(c, R(r1) + sext(h2, 16), 1, R(r2)); break;                              /* ST.B */
    case 0x3B: NEED_H2(); { u32 a = R(r1) + sext(h2 & ~1u, 16);
               if (h2 & 1) wm(c, a, 4, R(r2)); else wm(c, a, 2, R(r2)); } break;                    /* ST.W / ST.H */
    case 0x3C: case 0x3D:
        NEED_H2();
        if (!(h2 & 1)) {                                              /* JR / JARL disp22 */
            u32 d = sext(((u32)(h1 & 0x3f) << 16) | h2, 22); wr(c, r2, pc + 4); npc = pc + d; S.cycles += 2; break;
        }
        if (r2) { u32 a = R(r1) + sext((h2 & ~1u) | (op6 & 1), 16); wr(c, r2, rd(c, a, 1)); break; }  /* LD.BU */
        {   /* reg2 == 0, h2 bit0 == 1: PREPARE sub5 in {01,03,0B,13,1B}; else LD/ST disp23 (sub4 5,7,9,D,F) */
            int sub5 = h2 & 0x1f;
            if (!(sub5 == 0x01 || sub5 == 0x03 || sub5 == 0x0B || sub5 == 0x13 || sub5 == 0x1B)) goto disp23;
        }
        {
            /* PREPARE list12, imm5 [, sp/imm] */
            u32 imm5 = (h1 >> 1) & 31; u32 list = ((u32)h2 << 16) | (h1 & 1); u32 sp = R(3); u32 ff = (h2 >> 3) & 3;
            int sub = h2 & 0x1f; u32 epv = 0; int setep = 0;
            for (int i = 0; i < 12; i++) if (list >> L12_BIT[i] & 1) { sp -= 4; wm(c, sp & ~3u, 4, R(L12_REG[i])); S.cycles += 1; }
            sp -= imm5 << 2;
            if (sub != 0x01) {
                setep = 1;
                if (ff == 0) epv = sp;
                else if (ff == 1) { epv = sext(fetch16(c, pc + 4), 16); npc = pc + 6; }
                else if (ff == 2) { epv = (u32)fetch16(c, pc + 4) << 16; npc = pc + 6; }
                else { epv = fetch16(c, pc + 4) | ((u32)fetch16(c, pc + 6) << 16); npc = pc + 8; }
            }
            wr(c, 3, sp); if (setep) wr(c, 30, epv);
            break;
        }
    disp23: {
            /* LD/ST disp23 (format XIV, 48-bit): h1 = 00000 11110 b RRRRR ; h2 = wwwww ddddddd sub4 ; h3 = D16 */
            u32 h3 = fetch16(c, pc + 4); u32 r3 = h2 >> 11; u32 sub4 = h2 & 0xf; int bu = op6 & 1;
            u32 dlo = (h2 >> 4) & 0x7f; u32 disp = sext((h3 << 7) | dlo, 23); u32 a = R(r1) + disp; npc = pc + 6;
            if (!bu && sub4 == 0x5) wr(c, r3, sext(rd(c, a, 1), 8));
            else if (!bu && sub4 == 0x7) wr(c, r3, sext(rd(c, a & ~1u, 2), 16));
            else if (!bu && sub4 == 0x9) wr(c, r3, rd(c, a & ~1u, 4));
            else if (!bu && sub4 == 0xD) wm(c, a, 1, R(r3));
            else if (!bu && sub4 == 0xF) wm(c, a & ~1u, 4, R(r3));
            else if (bu && sub4 == 0x5) wr(c, r3, rd(c, a, 1));
            else if (bu && sub4 == 0x7) wr(c, r3, rd(c, a & ~1u, 2));
            else if (bu && sub4 == 0xD) wm(c, a & ~1u, 2, R(r3));
            else { illegal(c, pc, h1, h2, "disp23?"); return; }
            S.status = S.status ? S.status : 0; /* disp23 decode is unverified against firmware use */
            break; }
    case 0x3E: {                                                      /* SET1/NOT1/CLR1/TST1 bit#3, disp16[reg1] */
        NEED_H2(); u32 a = R(r1) + sext(h2, 16); u32 bit = (h1 >> 11) & 7; u32 kind = h1 >> 14;
        u32 v = rd(c, a, 1); setf(c, PSW_Z, !((v >> bit) & 1));
        if (kind == 0) wm(c, a, 1, v | (1u << bit)); else if (kind == 1) wm(c, a, 1, v ^ (1u << bit));
        else if (kind == 2) wm(c, a, 1, v & ~(1u << bit));
        S.cycles += 2; break; }
    case 0x3F: {
        NEED_H2();
        if (h2 & 1) { wr(c, r2, rd(c, R(r1) + sext(h2 & ~1u, 16), 2)); break; }                  /* LD.HU */
        u32 r3 = h2 >> 11, x = h2 & 0x7ff;
        if (x == 0x000) {
            if (r1 & 0x10) { fe_exc(c, pc, 0x60, 0x60); illegal(c, pc, h1, h2, "RIE"); return; }
            wr(c, r2, cond(c, r1 & 15)); break;                                                       /* SETF */
        }
        switch (x) {
        case 0x020: {                                                 /* LDSR reg2(RRRRR field), regID(rrrrr field) */
            u32 id = r2, v = R(r1);
            if (id == SR_ECR) break;
            if (id == SR_BSEL) { S.sr[SR_BSEL] = v; S.sysreg_bank_writes++; break; }
            if (id < 28 && S.sr[SR_BSEL] == 0x10) {                   /* EHSW0: SW_CTL / SW_CFG / SW_BASE */
                if (id == 0 && (v & 1)) { c->eh_cfg = c->sw_cfg; c->eh_base = c->sw_base; }
                else if (id == 1) c->sw_cfg = v & 1;
                else if (id == 3) c->sw_base = v & ~0x1FFFu;
                S.cycles += 2; break; }
            if (c->xbanks_on && S.sr[SR_BSEL] == 0x2000 && id >= 6 && id <= 10) { S.sr[id] = v; break; }  /* FPU bank: FPSR.. */
            if (c->xbanks_on && id < 28 && S.sr[SR_BSEL] && S.sr[SR_BSEL] != 0x10 && S.sr[SR_BSEL] != 0x11) {
                u32 *b = xbank(c, S.sr[SR_BSEL]); if (b) b[id] = v; S.cycles += 2; break; }
            if (id < 28 && S.sr[SR_BSEL] == 0x11) {                   /* EHSW1: EH_CFG / EH_BASE (EH_RESET read-only) */
                if (id == 1) c->eh_cfg = v & 1; else if (id == 3) c->eh_base = v & ~0x1FFFu;
                S.cycles += 2; break; }
            S.sr[id] = v; S.cycles += 2; break; }
        case 0x040:                                                   /* STSR regID(RRRRR), reg2(rrrrr) */
            if (c->xbanks_on && S.sr[SR_BSEL] == 0x2000 && r1 >= 6 && r1 <= 10) { wr(c, r2, S.sr[r1]); break; }
            if (c->xbanks_on && r1 < 28 && S.sr[SR_BSEL] && S.sr[SR_BSEL] != 0x10 && S.sr[SR_BSEL] != 0x11) {
                u32 *b = xbank(c, S.sr[SR_BSEL]);
                /* 0x1001 reg 1 = MPC (protection command): self-clearing after the command executes */
                wr(c, r2, (!b || (S.sr[SR_BSEL] == 0x1001 && r1 == 1)) ? 0 : b[r1]); break; }
            if (r1 < 28 && S.sr[SR_BSEL] == 0x10) { wr(c, r2, r1 == 1 ? c->sw_cfg : r1 == 3 ? c->sw_base : 0); break; }
            if (r1 < 28 && S.sr[SR_BSEL] == 0x11) { wr(c, r2, r1 == 1 ? c->eh_cfg : r1 == 3 ? c->eh_base : 0); break; }
            wr(c, r2, S.sr[r1]); break;
        case 0x080: wr(c, r2, shr_f(c, R(r2), R(r1))); break;
        case 0x082: wr(c, r3, shr_f(c, R(r2), R(r1))); break;
        case 0x0A0: wr(c, r2, sar_f(c, R(r2), R(r1))); break;
        case 0x0A2: wr(c, r3, sar_f(c, R(r2), R(r1))); break;
        case 0x0C0: wr(c, r2, shl_f(c, R(r2), R(r1))); break;
        case 0x0C2: wr(c, r3, shl_f(c, R(r2), R(r1))); break;
        case 0x0E0: case 0x0E2: case 0x0E4: case 0x0E6: {             /* SET1/NOT1/CLR1/TST1 reg2, [reg1] */
            u32 a = R(r1), bit = R(r2) & 7, v = rd(c, a, 1); setf(c, PSW_Z, !((v >> bit) & 1));
            if (x == 0x0E0) wm(c, a, 1, v | (1u << bit)); else if (x == 0x0E2) wm(c, a, 1, v ^ (1u << bit));
            else if (x == 0x0E4) wm(c, a, 1, v & ~(1u << bit));
            S.cycles += 2; break; }
        case 0x0EE: {                                                 /* CAXI [reg1], reg2, reg3 */
            u32 a = R(r1) & ~3u, tok = rd(c, a, 4); u32 res = sub_f(c, R(r2), tok);
            wm(c, a, 4, res == 0 ? R(r3) : tok); wr(c, r3, tok); S.cycles += 3; break; }
        case 0x100: { u32 v = r1; ei_exc(c, npc, 0x40 + v, v < 0x10 ? 0x40 : 0x50, 1); S.status = 0; return; }   /* TRAP */
        case 0x120: S.status = ST_HALT; S.pc = npc; return;          /* HALT */
        case 0x140:                                                   /* RETI */
            if (PSW & PSW_EP) { npc = S.sr[SR_EIPC]; PSW = S.sr[SR_EIPSW]; }
            else if (PSW & PSW_NP) { npc = S.sr[SR_FEPC]; PSW = S.sr[SR_FEPSW]; }
            else { npc = S.sr[SR_EIPC]; PSW = S.sr[SR_EIPSW]; S.eiret_n++; }
            S.cycles += 3; break;
        case 0x144: npc = S.sr[SR_CTPC]; PSW = S.sr[SR_CTPSW]; S.cycles += 3; break;                         /* CTRET */
        case 0x148: if (!(PSW & PSW_EP)) S.eiret_n++;                 /* EIRET from an interrupt (EP=0) */
                    npc = S.sr[SR_EIPC]; PSW = S.sr[SR_EIPSW]; S.cycles += 3; break;
        case 0x14A: npc = S.sr[SR_FEPC]; PSW = S.sr[SR_FEPSW]; S.cycles += 3; break;                         /* FERET */
        case 0x160:
            if (r2 == 0 && r1 == 0) { PSW |= PSW_ID; break; }         /* DI */
            if (r2 == 0x10 && r1 == 0) { PSW &= ~PSW_ID; break; }     /* EI */
            if (r2 == 0x1A) {                                         /* SYSCALL vector8 (V850E2M; TVA OS) */
                u32 v = (r1 & 0x1F) | (((u32)h2 >> 11) & 7) << 5, size = S.sr[SR_SCCFG] & 0xFF, base = S.sr[SR_SCBP];
                S.sr[SR_EIPC] = npc; S.sr[SR_EIPSW] = PSW; S.sr[SR_EIIC] = 0x8000 + v;
                S.sr[SR_ECR] = (S.sr[SR_ECR] & 0xFFFF0000u) | (0x8000 + v);
                PSW |= PSW_EP | PSW_ID;
                npc = base + rd(c, base + ((v <= size ? v : 0) << 2), 4); S.cycles += 5; break; }
            illegal(c, pc, h1, h2, "syscall"); return;
        case 0x200: { u32 v = (R(r2) << 1) | (u32)cond(c, r1 & 15); wr(c, r2, v); break; }               /* SASF */
        case 0x220: case 0x222: {                                     /* MUL / MULU reg1, reg2, reg3 */
            u64 p = (x == 0x220) ? (u64)((s64)(s32)R(r2) * (s64)(s32)R(r1)) : (u64)R(r2) * (u64)R(r1);
            wr(c, r2, (u32)p); wr(c, r3, (u32)(p >> 32)); S.cycles += 1; break; }
        case 0x280: case 0x282: case 0x2C0: case 0x2C2: case 0x2FC: case 0x2FE: {   /* DIVH/DIVHU/DIV/DIVU/DIVQ/DIVQU */
            int half = (x == 0x280 || x == 0x282), uns = (x & 2) != 0;
            u32 dv = half ? (uns ? (R(r1) & 0xffff) : sext(R(r1), 16)) : R(r1); u32 nv = R(r2), q, m;
            if (dv == 0) { setf(c, PSW_OV, 1); if (S.strict) { S.status = ST_DIV0; S.fault_pc = pc; return; } break; }
            if (!uns && nv == 0x80000000u && dv == 0xffffffffu) { q = 0x80000000u; m = 0; setf(c, PSW_OV, 1); }
            else if (uns) { q = nv / dv; m = nv % dv; setf(c, PSW_OV, 0); }
            else { q = (u32)((s32)nv / (s32)dv); m = (u32)((s32)nv % (s32)dv); setf(c, PSW_OV, 0); }
            zs(c, q); wr(c, r2, q); wr(c, r3, m);                     /* reg2==reg3 -> remainder (manual) */
            S.cycles += 34; break; }
        default:
            if ((x & 0x701) == 0x500) {                               /* MADDF/MSUBF/NMADDF/NMSUBF.S reg1,reg2,reg3,reg4 */
                u32 r4 = (((u32)h2 >> 1) & 15) * 2 + (((u32)h2 >> 7) & 1);  /* reg4 = h2[4:1]*2 + h2[7] (Float.sinc) */
                float a = f_of(R(r2)), b = f_of(R(r1)), d = f_of(R(r3)), m = a * b, v;   /* unfused (OPEN: E2M rounding) */
                switch ((h2 >> 5) & 3) { case 0: v = m + d; break; case 1: v = m - d; break; case 2: v = -(m + d); break; default: v = -(m - d); }
                wr(c, r4, u_of(v)); S.cycles += 1; break;
            }
            if ((x & 0x780) == 0x400 || (x & 0x7F8) == 0x4E0) {      /* V850E2M FPU (single/double) */
                u32 *fpsr = &S.sr[6]; int sub = x & 0x1F, dbl;
                #define DR(r) d_of(R((r) & 30), R(((r) & 30) | 1))
                #define DW(r, v) do { u64 _t = ud_of(v); wr(c, (r) & 30, (u32)_t); wr(c, ((r) & 30) | 1, (u32)(_t >> 32)); } while (0)
                #define LR(r) (((u64)R(((r) & 30) | 1) << 32) | R((r) & 30))
                #define LW(r, v) do { u64 _t = (v); wr(c, (r) & 30, (u32)_t); wr(c, ((r) & 30) | 1, (u32)(_t >> 32)); } while (0)
                int rm = (*fpsr >> 18) & 3, md = rm == 0 ? 0 : rm == 1 ? 1 : rm == 2 ? 2 : 3;
                S.cycles += 1;
                if ((x & 0x7F8) == 0x4E0) {                           /* FMAF/FMSF/FNMAF/FNMSF.S: reg3 = +-(reg2*reg1 +- reg3) */
                    float a = f_of(R(r2)), b = f_of(R(r1)), d = f_of(R(r3)), v;
                    switch ((x >> 1) & 3) { case 0: v = fmaf(a, b, d); break; case 1: v = fmaf(a, b, -d); break;
                                            case 2: v = -fmaf(a, b, d); break; default: v = -fmaf(a, b, -d); }
                    wr(c, r3, u_of(v)); break; }
                switch (x & 0x7E0) {
                case 0x400: {                                         /* CMOVF.S/.D, TRFSR */
                    u32 cc = (*fpsr >> (24 + ((h2 >> 1) & 7))) & 1;
                    if (h1 == 0x07E0 && r3 == 0 && !(x & 0x10)) { setf(c, PSW_Z, cc); break; }
                    if (x & 0x10) { if (cc) { wr(c, r3 & 30, R(r1 & 30)); wr(c, (r3 & 30) | 1, R((r1 & 30) | 1)); }
                                    else { wr(c, r3 & 30, R(r2 & 30)); wr(c, (r3 & 30) | 1, R((r2 & 30) | 1)); } }
                    else wr(c, r3, cc ? R(r1) : R(r2));
                    break; }
                case 0x420: {                                         /* CMPF.S/.D fcond, reg2, reg1, cc */
                    int fc = (h2 >> 11) & 15; double a, b;
                    if (x & 0x10) { a = DR(r2); b = DR(r1); } else { a = f_of(R(r2)); b = f_of(R(r1)); }
                    int un = isnan(a) || isnan(b);
                    u32 bit = ((fc & 1) && un) || ((fc & 2) && !un && a == b) || ((fc & 4) && !un && a < b);
                    u32 m = 1u << (24 + ((h2 >> 1) & 7)); *fpsr = (*fpsr & ~m) | (bit ? m : 0); break; }
                case 0x440: {                                         /* unary / conversions, op by (sub, reg1 field) */
                    int k = r1 & 15, uns = (r1 >> 4) & 1, mode = k == 4 ? md : k;   /* 1 trunc 2 ceil 3 floor 4 cvt */
                    switch (sub) {
                    case 0x00: wr(c, r3, f2w(f_of(R(r2)), mode, uns)); break;                       /* .S -> W/UW */
                    case 0x02: if (k == 0) { float v = uns ? (float)R(r2) : (float)(s32)R(r2); wr(c, r3, u_of(v)); }
                               else { float v = uns ? (float)LR(r2) : (float)(s64)LR(r2); wr(c, r3, u_of(v)); } break; /* W/L -> S */
                    case 0x04: LW(r3, f2l(f_of(R(r2)), mode, uns)); break;                          /* .S -> L/UL */
                    case 0x08: wr(c, r3, k == 0 ? R(r2) & 0x7FFFFFFFu : R(r2) ^ 0x80000000u); break; /* ABSF/NEGF.S */
                    case 0x0E: { float a = f_of(R(r2)), v = k == 0 ? sqrtf(a) : k == 1 ? 1.0f / a : 1.0f / sqrtf(a);
                                 wr(c, r3, u_of(v)); S.cycles += 12; break; }                        /* SQRTF/RECIPF/RSQRTF.S */
                    case 0x10: wr(c, r3, f2w(DR(r2), mode, uns)); break;                            /* .D -> W/UW */
                    case 0x12: if (k == 0) DW(r3, uns ? (double)R(r2) : (double)(s32)R(r2));        /* W -> D */
                               else if (k == 1) DW(r3, uns ? (double)LR(r2) : (double)(s64)LR(r2)); /* L -> D */
                               else if (k == 2) DW(r3, (double)f_of(R(r2)));                        /* S -> D */
                               else wr(c, r3, u_of((float)DR(r2)));                                 /* D -> S */
                               break;
                    case 0x14: LW(r3, f2l(DR(r2), mode, uns)); break;                               /* .D -> L/UL */
                    case 0x18: { u32 hi = R((r2 & 30) | 1); wr(c, r3 & 30, R(r2 & 30));
                                 wr(c, (r3 & 30) | 1, k == 0 ? hi & 0x7FFFFFFFu : hi ^ 0x80000000u); break; } /* ABSF/NEGF.D */
                    case 0x1E: { double a = DR(r2); DW(r3, k == 0 ? sqrt(a) : k == 1 ? 1.0 / a : 1.0 / sqrt(a)); S.cycles += 20; break; }
                    default: goto fpu_bad;
                    }
                    break; }
                case 0x460: {                                         /* ADDF/SUBF/MULF/MAXF/MINF/DIVF .S/.D: reg3 = reg2 op reg1 */
                    dbl = (sub & 0x10) != 0; int op = sub & 0xF;
                    if (!dbl) { float a = f_of(R(r2)), b = f_of(R(r1)), v;
                        switch (op) { case 0: v = a + b; break; case 2: v = a - b; break; case 4: v = a * b; break;
                                      case 8: v = (isnan(a) || isnan(b)) ? NAN : fmaxf(a, b); break;
                                      case 0xA: v = (isnan(a) || isnan(b)) ? NAN : fminf(a, b); break;
                                      case 0xE: v = a / b; S.cycles += 12; break; default: goto fpu_bad; }
                        wr(c, r3, u_of(v)); }
                    else { double a = DR(r2), b = DR(r1), v;
                        switch (op) { case 0: v = a + b; break; case 2: v = a - b; break; case 4: v = a * b; break;
                                      case 8: v = (isnan(a) || isnan(b)) ? NAN : fmax(a, b); break;
                                      case 0xA: v = (isnan(a) || isnan(b)) ? NAN : fmin(a, b); break;
                                      case 0xE: v = a / b; S.cycles += 25; break; default: goto fpu_bad; }
                        DW(r3, v); }
                    break; }
                default: fpu_bad:
                    S.status = ST_UNIMPL; S.fault_pc = pc; snprintf(S.msg, sizeof S.msg, "unimpl fpu %04x %04x @%08x", h1, h2, pc); return;
                }
                #undef DR
                #undef DW
                #undef LR
                #undef LW
                break;
            }
            if ((x & 0x7c0) == 0x240) {                               /* MUL/MULU imm9, reg2, reg3 */
                u32 imm9 = (((h2 >> 2) & 0xf) << 5) | r1; int uns = (h2 >> 1) & 1;
                u64 p = uns ? (u64)R(r2) * (u64)imm9 : (u64)((s64)(s32)R(r2) * (s64)(s32)sext(imm9, 9));
                wr(c, r2, (u32)p); wr(c, r3, (u32)(p >> 32)); S.cycles += 1; break;
            }
            if ((x & 0x7e1) == 0x300) { wr(c, r3, cond(c, (h2 >> 1) & 15) ? sext(r1, 5) : R(r2)); break; }  /* CMOV imm5 */
            if ((x & 0x7e1) == 0x320) { wr(c, r3, cond(c, (h2 >> 1) & 15) ? R(r1) : R(r2)); break; }        /* CMOV reg */
            if (x == 0x39A) { wr(c, r3, sat_sub(c, R(r2), R(r1))); break; }                                  /* SATSUB 3op */
            if (x == 0x3BA) { wr(c, r3, sat_add(c, R(r2), R(r1))); break; }                                  /* SATADD 3op */
            if ((x & 0x7e1) == 0x380) { u32 b = (u32)cond(c, (h2 >> 1) & 15);                                /* SBF */
                u32 a = R(r2), d = R(r1), r = a - d - b; setf(c, PSW_CY, (u64)a < (u64)d + b);
                setf(c, PSW_OV, ((a ^ d) & (a ^ r)) >> 31); zs(c, r); wr(c, r3, r); break; }
            if ((x & 0x7e1) == 0x3A0) { u32 b = (u32)cond(c, (h2 >> 1) & 15);                                /* ADF */
                u32 a = R(r2), d = R(r1); u64 w = (u64)a + d + b; u32 r = (u32)w; setf(c, PSW_CY, w >> 32);
                setf(c, PSW_OV, (~(a ^ d) & (a ^ r)) >> 31); zs(c, r); wr(c, r3, r); break; }
            S.status = ST_UNIMPL; S.fault_pc = pc; snprintf(S.msg, sizeof S.msg, "unimpl ext %04x %04x @%08x", h1, h2, pc);
            return;
        }
        break; }
    default:
        illegal(c, pc, h1, 0, "op6"); return;
    }
    if (S.status) { S.fault_pc = pc; return; }
    S.pc = npc; S.steps++;
}

/* ------------------------------------------------------------------ API */
CPU *v850_new(void) { CPU *c = calloc(1, sizeof(CPU)); c->s.sr[SR_PSW] = 0x20; c->s.sr[SR_EIPSW] = 0x20;
                      c->s.sr[SR_FEPSW] = 0x20; c->s.strict = 1; return c; }
void v850_free(CPU *c) { free(c); }
size_t v850_sizeof_state(void) { return sizeof(State); }
State *v850_state(CPU *c) { return &c->s; }
int v850_add_region(CPU *c, u32 base, u32 size, void *p, int ro) {
    if (c->nreg >= 16) return -1; c->reg[c->nreg++] = (Region){ base, size, p, ro, 0 }; return c->nreg; }
int v850_add_mmio(CPU *c, u32 base, u32 size, void *p, void *trap) {
    if (c->nreg >= 16) return -1; c->reg[c->nreg++] = (Region){ base, size, p, 0, trap }; return c->nreg; }
void v850_set_xbanks(CPU *c, int on) { c->xbanks_on = on; }
u32 v850_eh(CPU *c, int which) { return which == 0 ? c->eh_base : which == 1 ? c->eh_cfg : which == 2 ? c->sw_base : c->sw_cfg; }
void v850_set_slow(CPU *c, u32 num) { c->slow_num = num; c->slow_acc = 0; }
void v850_sp_track(CPU *c, int on) { c->sp_track = on; c->sp_min = 0xFFFFFFFFu; }
u32 v850_sp_min(CPU *c) { return c->sp_min; }
void v850_sampler(CPU *c, u64 period, u32 *buf, u32 cap) { c->samp_period = period; c->samp_next = c->s.cycles + period; c->samp_buf = buf; c->samp_cap = cap; c->samp_n = 0; }
u32 v850_samp_n(CPU *c) { return c->samp_n; }
int v850_isr_depth(CPU *c) { return c->isr_depth; }
void v850_set_dma(CPU *c, u32 base, u32 stride) { c->dma_base = base; c->dma_stride = stride; }
u32 v850_dma_count(CPU *c, int ch) { return ch < 16 ? c->dma_count[ch] : 0; }
void v850_set_cb(CPU *c, periph_cb cb, void *user) { c->cb = cb; c->user = user; }
void v850_set_zc(CPU *c, u32 *a, int n) { c->nzc = n > 128 ? 128 : n; for (int k = 0; k < c->nzc; k++) { c->zc[k][0] = a[2 * k]; c->zc[k][1] = a[2 * k + 1]; } }
void v850_set_stops(CPU *c, u32 *a, int n) { c->nstops = n > 64 ? 64 : n; memcpy(c->stops, a, c->nstops * 4); }
u32 v850_read(CPU *c, u32 a, int n) { u32 st = c->s.status; u32 v = rd(c, a, n); c->s.status = st; return v; }
void v850_write(CPU *c, u32 a, int n, u32 v) { u32 st = c->s.status; int w = c->wlog_on; c->wlog_on = 0; wm(c, a, n, v); c->wlog_on = w; c->s.status = st; }
void v850_irq(CPU *c, u32 code, u32 addr) { c->irq_pending = 1; c->irq_code = code; c->irq_addr = addr; }
void v850_irq_clear(CPU *c) { c->irq_pending = 0; }
void v850_set_irq_stop(CPU *c, int on) { c->irq_stop = on; }
void v850_set_cycle_limit(CPU *c, u64 lim) { c->cycle_limit = lim; }
void v850_set_rwatch(CPU *c, u32 lo, u32 hi, int on) { c->rl_lo = lo; c->rl_hi = hi; c->rl_on = on; if (on) { memset(c->rl_cnt, 0, sizeof c->rl_cnt); c->rl_total = 0; } }
u32 *v850_rwatch_keys(CPU *c) { return c->rl_key; }
u32 *v850_rwatch_cnt(CPU *c) { return c->rl_cnt; }
u64 v850_rwatch_total(CPU *c) { return c->rl_total; }
void v850_set_wwatch(CPU *c, u32 lo, u32 hi, int on) { c->ww_lo = lo; c->ww_hi = hi; c->ww_on = on; c->ww_hit = 0; }
void v850_wwatch_info(CPU *c, u32 *out) { out[0] = c->ww_pc; out[1] = c->ww_addr; out[2] = c->ww_val; }
void v850_wlog(CPU *c, int on) { c->wlog_on = on; c->wlog_n = 0; }
int v850_wlog_n(CPU *c) { return c->wlog_n; }
u32 *v850_wlog_ptr(CPU *c) { return c->wlog; }

u32 v850_step(CPU *c) { u32 en = c->s.eiret_n; c->s.status = 0; step(c);
                        if (c->ci_on) { if (c->s.eiret_n != en && c->isr_depth > 0) c->isr_depth--; ci_post(c, en); }
                        return c->s.status; }

/* ---- INTC + timer engine API (periph.py drives configuration; see ci_* above) */
int v850_ci_enable(CPU *c, u32 cmor0, int taub_irq0, int tauj_irq0, int half) {
    Region *g = find(c, 0xFFFF6000, 0x420); if (!g) return -1;
    c->icb = g->p + (0xFFFF6000 - g->base); c->ci_cmor = cmor0; c->taub_irq0 = taub_irq0; c->tauj_irq0 = tauj_irq0;
    c->irq87_half = half; c->offered = -1; c->ci_on = 1;
    for (int ch = 0; ch < 256; ch++) icw(c, ch, 0x008F);                         /* reset value (periph.ic default) */
    c->tim[0].irq = c->tim[1].irq = -1; c->due_dirty = 1; return 0;
}
u32 v850_ci_ic(CPU *c, int ch) { return icv(c, ch); }
void v850_ci_ic_set(CPU *c, int ch, u32 v) { icw(c, ch, v & 0xFFFF); }
void v850_ci_raise(CPU *c, int ch) { ci_raise(c, ch); ci_arbitrate(c); }
void v850_ci_taub_start(CPU *c, int m, u64 period) { c->taub[m].on = 1; c->taub[m].t0 = c->s.cycles; c->taub[m].period = period;
                                                     c->taub[m].k = 0; ci_masters(c); c->due_dirty = 1; }
void v850_ci_taub_stop(CPU *c, int m) { c->taub[m].on = 0; c->due_dirty = 1; }
void v850_ci_tauj_start(CPU *c, int m, u64 period) { c->tauj[m].on = 1; c->tauj[m].next = c->s.cycles + period;
                                                     c->tauj[m].period = period; c->tauj[m].pend = 0; c->due_dirty = 1; }
void v850_ci_tauj_stop(CPU *c, int m) { c->tauj[m].on = 0; c->due_dirty = 1; }
void v850_ci_tauj_pend(CPU *c, int m, u64 period) { if (c->tauj[m].on) c->tauj[m].pend = period; }
void v850_ci_tim(CPU *c, int i, int on, u64 cmp, int irq) { if (on) { c->tim[i].on = 1; c->tim[i].t0 = c->s.cycles; }
                                                           c->tim[i].cmp = cmp; c->tim[i].irq = irq; c->due_dirty = 1; }
void v850_ci_state(CPU *c, u64 *o) {               /* taub on/t0/period x16, tauj on/next/period x4, tim on/t0/cmp x2 */
    for (int m = 0; m < 16; m++) { o[3 * m] = c->taub[m].on; o[3 * m + 1] = c->taub[m].t0; o[3 * m + 2] = c->taub[m].period; }
    for (int m = 0; m < 4; m++) { o[48 + 3 * m] = c->tauj[m].on; o[49 + 3 * m] = c->tauj[m].next; o[50 + 3 * m] = c->tauj[m].period; }
    for (int i = 0; i < 2; i++) { o[60 + 3 * i] = c->tim[i].on; o[61 + 3 * i] = c->tim[i].t0; o[62 + 3 * i] = c->tim[i].cmp; }
}
void v850_ci_stats(CPU *c, u64 *o) {               /* per channel: count, missed, lat_sum, lat_max, dur_sum, dur_max, dur_n */
    for (int ch = 0; ch < 256; ch++) { u64 *r = o + 7 * ch; r[0] = c->irq_cnt[ch]; r[1] = c->irq_missed[ch]; r[2] = c->lat_sum[ch];
        r[3] = c->lat_max[ch]; r[4] = c->dur_sum[ch]; r[5] = c->dur_max[ch]; r[6] = c->dur_n[ch]; }
}
void v850_ci_stats_clear(CPU *c, int counts) {
    memset(c->irq_missed, 0, sizeof c->irq_missed); memset(c->lat_sum, 0, sizeof c->lat_sum); memset(c->lat_max, 0, sizeof c->lat_max);
    memset(c->dur_sum, 0, sizeof c->dur_sum); memset(c->dur_max, 0, sizeof c->dur_max); memset(c->dur_n, 0, sizeof c->dur_n);
    if (counts) memset(c->irq_cnt, 0, sizeof c->irq_cnt);
}
u32 v850_run(CPU *c, u64 maxsteps) {
    c->s.status = 0;
    for (u64 i = 0; i < maxsteps; i++) {
        if (c->irq_pending && !(c->s.sr[SR_PSW] & (PSW_ID | PSW_NP))) {
            c->irq_pending = 0; ei_exc(c, c->s.pc, c->irq_code, (c->eh_cfg & 1) ? 0x80 : c->irq_addr, 0); c->s.cycles += 4;
            if (c->isr_depth < 32) c->isr_stack[c->isr_depth] = c->irq_code; c->isr_depth++;
            if (c->ci_on) { ci_accept(c); ci_timers(c); ci_arbitrate(c); }
            if (c->irq_stop) { c->s.status = ST_IRQ; return ST_IRQ; }
        }
        if (c->cycle_limit && c->s.cycles >= c->cycle_limit) { c->s.status = ST_CYCLES; return ST_CYCLES; }
        for (int k = 0; k < c->nstops; k++) if (c->s.pc == c->stops[k] && i) { c->s.status = ST_STOP_PC; return ST_STOP_PC; }
        u32 en = c->s.eiret_n; u64 cy0 = c->s.cycles;
        step(c);
        if (c->slow_num) { c->slow_acc += c->slow_num * (u32)(c->s.cycles - cy0); c->s.cycles += c->slow_acc >> 10; c->slow_acc &= 1023; }
        if (c->s.eiret_n != en && c->isr_depth > 0) c->isr_depth--;
        if (c->ci_on) ci_post(c, en);
        if (c->sp_track && c->s.r[3] < c->sp_min) c->sp_min = c->s.r[3];
        while (c->samp_period && c->s.cycles >= c->samp_next && c->samp_n < c->samp_cap) {
            c->samp_buf[2 * c->samp_n] = c->s.pc;
            c->samp_buf[2 * c->samp_n + 1] = c->isr_depth > 0 && c->isr_depth <= 32 ? c->isr_stack[c->isr_depth - 1] : 0;
            c->samp_n++; c->samp_next += c->samp_period;
        }
        if (c->s.status) return c->s.status;
        if (c->irq_stop && c->s.eiret_n != en) { c->s.status = ST_EIRET; return ST_EIRET; }   /* host re-arbitrates */
        if (c->ww_hit) { c->ww_hit = 0; c->s.status = ST_WATCH; return ST_WATCH; }
    }
    c->s.status = ST_MAXSTEPS; return ST_MAXSTEPS;
}
