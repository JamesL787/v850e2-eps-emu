"""step-trace the last N instructions before a stop: python3 tva/trace.py STOP_STEPS N"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tvaboot
if __name__ == "__main__":
    stop, n = int(float(sys.argv[1])), int(sys.argv[2])
    c, p, ram = tvaboot.make()
    c.run(max(0, stop - n))
    rows = []
    for _ in range(n + 5):
        pc = c.s.pc; st = c.step()
        rows.append("%08x  %08x  r1=%08x r6=%08x r7=%08x r10=%08x r11=%08x r12=%08x r13=%08x lp=%08x sp=%08x" % (
            pc, c.read(pc, 4) if pc < 0x100000 else 0, *[c.s.r[i] for i in (1, 6, 7, 10, 11, 12, 13, 31, 3)]))
        if st not in (0, 2): rows.append("STOP " + c.status_str()); break
    print("\n".join(rows[-n - 2:]))
