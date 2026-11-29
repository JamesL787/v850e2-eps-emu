"""Stress run: fault-monitored replay with the C-core stress knobs.
  python3 stress.py [--slow F] [--seg seg9.pkl --start 27 --secs 6] [--img pilot_port|car:app.bin] [--out f.pkl] [--quiet]
Reports: CPU time split from PC samples every SAMP cycles (interrupt code -> channel, background top PCs), stack
low-water (r3 minimum vs the stack top at replay start), per-channel interrupt count / missed requests (raised while
the previous one was still pending) / latency (raise -> accept) / duration (accept -> EIRET, incl. nested ISRs) and
load, watchdog intervals, fault-monitor verdict. Cycle model = manual best case (no flash wait states, no pipeline
stalls): absolute load and margins are OPTIMISTIC; slowdown (--slow 0.1 = every instruction 10 % longer, timers
unchanged) shows the failure order and the margin in that model."""
import _env, paths  # noqa: F401  (sys.path + data/out locations)
import sys, os, collections, pickle, argparse
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
SAMP = 400                                  # cycles = 5 us at 80 MHz
IDLE = (0x519B0, 0x519D6)   # background idle loop (Pilot/T6Z app): polls flag 0xFEDFCD9C, counts, every 128 passes a job


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--slow", type=float, default=0.0); ap.add_argument("--seg", default="seg9.pkl")
    ap.add_argument("--start", type=float, default=27.0); ap.add_argument("--secs", type=float, default=6.0)
    ap.add_argument("--img", default="pilot_port"); ap.add_argument("--out"); ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--warm", type=float, default=1.0, help="seconds after replay start excluded from load stats")
    a = ap.parse_args()
    img = a.img
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "v850emu")); import boot; img, rwd = boot.image_arg(img)
    if rwd: os.environ["V850_APP"] = rwd
    idle_lo, idle_hi = boot.ca(img, IDLE[0]), boot.ca(img, IDLE[1])
    import run_m4, faultmon
    r, on = run_m4.setup(paths.data(a.seg), 54.4, a.start, img)
    c, p = r.c, r.p
    c.set_slow(a.slow); c.sp_track(True); sp0 = c.s.r[3]
    mon = faultmon.FaultMon(r); cb = mon.wrap(on)
    r.advance(a.warm, cb)                                       # power-up / settle, not in the load statistics
    p.stats_clear()
    cy0 = c.s.cycles; c.sampler(SAMP)
    r.advance(a.secs - a.warm, cb); mon.finish()
    span = c.s.cycles - cy0; S = c.samples()
    byirq = collections.Counter((code - 0x80) // 0x10 if code else -1 for pc, code in S)
    bg = collections.Counter(pc for pc, code in S if not code)
    idle = sum(1 for pc, code in S if not code and idle_lo <= pc < idle_hi)
    res = {"idle": idle / max(1, len(S)), "slow": a.slow, "span": span, "n": len(S), "byirq": dict(byirq), "bg_top": bg.most_common(25), "sp0": sp0, "sp_min": c.sp_min(),
           "irq": {ch: {"count": p.irq_count[ch], "missed": p.irq_missed[ch], "lat_max": p.irq_lat[ch][1],
                        "dur_mean": p.irq_dur[ch][0] / max(1, p.irq_dur[ch][2]), "dur_max": p.irq_dur[ch][1], "n": p.irq_dur[ch][2],
                        "dur_sum": p.irq_dur[ch][0]} for ch in sorted(set(p.irq_dur) | set(p.irq_missed))},
           "verdict": mon.verdict()[0], "flags": mon.verdict()[1], "wd": mon.wd, "mon_text": mon.text(),
           "tx": [(cy, cid, d) for cy, cid, ext, d, m in p.fcn0.tx_log]}
    if a.out: pickle.dump(res, open(a.out, "wb"))
    if a.quiet: print("slow %+.0f%%: idle %.1f%% %s missed %s wd max %.2f ms" % (100 * a.slow, 100 * res["idle"], res["verdict"], dict((k, v["missed"]) for k, v in res["irq"].items() if v["missed"]), mon.wd[3])); return
    print("slowdown %+.1f %%, %.2f s measured, %d samples (every %d cycles)" % (100 * a.slow, span / 80e6, len(S), SAMP))
    print("CPU time by context (PC samples):")
    for k, n in byirq.most_common(): print("  %-14s %6.2f %%" % ("background" if k < 0 else "INT%d" % k, 100 * n / len(S)))
    print("TRUE IDLE (loop %x-%x, no interrupt): %.2f %%" % (IDLE[0], IDLE[1], 100 * res["idle"]))
    print("background top PCs:", " ".join("%x:%.1f%%" % (pc, 100 * n / len(S)) for pc, n in bg.most_common(12)))
    print("stack: top at start %08x, low-water %08x -> %d bytes used below it" % (sp0, c.sp_min(), sp0 - c.sp_min()))
    print("interrupts (measured window):")
    for ch, s in res["irq"].items():
        print("  INT%-3d count %6d missed %4d  latency max %5.1f us  duration mean %6.1f max %6.1f us  load %5.2f %%" % (
            ch, s["n"], s["missed"], s["lat_max"] / 80, s["dur_mean"] / 80, s["dur_max"] / 80, 100 * s["dur_sum"] / span))
    print(mon.text().splitlines()[0])


if __name__ == "__main__":
    main()
