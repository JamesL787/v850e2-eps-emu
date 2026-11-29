"""A/B equivalence: run two firmware images through the same logged replays and report every difference, bit for bit.
  python3 ab.py A B [--scen parking,highway] [--allow spec.json] [--out dir]
A / B: an image name (pilot, pilot_port, ridge) or a plain application payload (laid over the car's flash image, see smoke_boot). Each side runs in its own process (env V850_APP), same replay, same
stand-ins, plant on. Captured per side: every CAN TX (cycle, id, data), every fault report (0x53820 id -> first
cycle), EPS state/run/fault word every 10 ms, full RAM image every CHK s and at the end.
Report: image byte diff (ranges), CAN diffs per ID (frames differing, first time, differing-bit mask per byte, count
or timing mismatch), fault/state diffs, RAM diffs (ranges, gp-relative names) per checkpoint.
--allow spec.json: {"can": {"0x18F": "0000ffff00000000"}, "ram": [["gp-0x45D4", 2], ["0xFEDFB000", 16]],
"ram_any": false, "note": "..."} -> differences outside it are UNEXPECTED; exit 1 if any. Without --allow every
difference is listed (and any CAN/fault/state/RAM difference fails). TX timing (cycle-stamp shifts, which any code
change causes) is reported separately and only fails with --strict-timing.
"""
import _env, paths  # noqa: F401  (sys.path + data/out locations)
import sys, os, json, pickle, subprocess, collections, hashlib
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(os.path.dirname(HERE), "v850emu"))
GP = 0xFEE03400; CHK = 0.5; STRICT_T = False
SCEN = {"parking": ("seg9.pkl", 27.0, 6.0), "highway": ("seg99.pkl", 51.0, 4.0)}


def side_env(img):
    env = dict(os.environ); env.pop("V850_APP", None)
    import boot; name, rwd = boot.image_arg(img)
    if rwd: env["V850_APP"] = rwd
    return env, name


def worker(img_name, seg, start, secs, out):
    import run_m4
    r, on_ms = run_m4.setup(paths.data(seg), 54.4, start, img_name)
    import faultmon, boot; gv = lambda o: boot.gv(img_name, o)
    mon = faultmon.FaultMon(r); faults = {}
    on_ms = mon.wrap(on_ms)
    st = []; rams = []; nxt = [r.c.s.cycles]
    def cb(rr):
        on_ms(rr); c = rr.c
        if (c.s.cycles - rr.c0) // 800000 != len(st) - 1:
            st.append((c.s.cycles, c.read(gv(0x6138), 1), c.read(gv(0x4CF4), 1), c.read(gv(0x61DA), 2)))
        if c.s.cycles >= nxt[0]: rams.append((c.s.cycles, bytes(rr.ram))); nxt[0] += int(CHK * 80e6)
    tx0 = len(r.p.fcn0.tx_log)
    r.advance(secs, cb); rams.append((r.c.s.cycles, bytes(r.ram))); mon.finish()
    for e in mon.ev:
        if e[1] == "CONFIRM": faults.setdefault(e[2], round(e[0], 4))
    img = bytes(r.c.read(a, 1) for a in range(0x10000, 0x60000))
    pickle.dump({"tx": [(cy, cid, d) for cy, cid, ext, d, m in r.p.fcn0.tx_log[tx0:]], "faults": faults, "st": st, "rams": rams,
                 "mon": {"verdict": mon.verdict()[0], "ev": mon.ev, "wd": mon.wd, "new_regs": mon.new_regs, "text": mon.text()},
                 "c0": r.c0, "img": img, "final": r.c.s.cycles}, open(out, "wb"))


def ranges(addrs, gap=4):
    out = []
    for a in sorted(addrs):
        if out and a - out[-1][1] <= gap: out[-1][1] = a
        else: out.append([a, a])
    return out


def name(a):
    return "gp-0x%X" % (GP - a) if GP - 0x8000 <= a < GP + 0x8000 and a <= GP else "0x%08X" % a


def compare(A, B, allow, scen):
    unexpected = []; L = []; T = []
    can_allow = {int(k, 16): bytes.fromhex(v) for k, v in allow.get("can", {}).items()}
    ram_allow = []
    for nm, n in allow.get("ram", []):
        a = GP - int(nm[3:], 16) if nm.startswith("gp-") else int(nm, 16); ram_allow.append((a, a + n))
    # CAN
    ta, tb = collections.defaultdict(list), collections.defaultdict(list)
    for cy, cid, d in A["tx"]: ta[cid].append((cy, d))
    for cy, cid, d in B["tx"]: tb[cid].append((cy, d))
    for cid in sorted(set(ta) | set(tb)):
        a, b = ta[cid], tb[cid]; n = min(len(a), len(b)); mask = bytearray(8); nd = 0; first = None; tdiff = 0
        for i in range(n):
            if a[i][0] != b[i][0]: tdiff += 1
            x = bytes(p ^ q for p, q in zip(a[i][1].ljust(8, b"\0"), b[i][1].ljust(8, b"\0")))
            if any(x):
                nd += 1; first = first if first is not None else (a[i][0] - A["c0"]) / 80e6
                for k in range(8): mask[k] |= x[k]
        sh = [b[i][0] - a[i][0] for i in range(n)]
        if nd or len(a) != len(b):
            ok = (cid in can_allow and not any(mask[k] & ~can_allow[cid][k] & 0xFF for k in range(8)) and len(a) == len(b))
            L.append("  CAN 0x%03X: %d/%d frames differ (first t+%.3f s), bit mask %s%s  %s" % (
                cid, nd, n, first or 0, mask.hex(), "" if len(a) == len(b) else " COUNT %d vs %d" % (len(a), len(b)),
                "allowed" if ok else "UNEXPECTED"))
            if not ok: unexpected.append("%s CAN 0x%03X" % (scen, cid))
        if tdiff:
            T.append("0x%03X %d/%d shifted %+.1f..%+.1f us" % (cid, tdiff, n, min(sh) / 80, max(sh) / 80))
            if STRICT_T: unexpected.append("%s timing 0x%03X" % (scen, cid))
    if T: L.append("  TX timing (cycle stamps; informational%s): %s" % (", STRICT" if STRICT_T else "", "; ".join(T)))
    # fault monitor (faultmon.py): verdicts, confirmed faults, EEPROM writes, exceptions/core stops, watchdog
    ma, mb = A["mon"], B["mon"]
    L.append("  fault monitor: A %s, B %s; watchdog kicks %d / %d (max interval %.2f / %.2f ms)" % (ma["verdict"], mb["verdict"], ma["wd"][0], mb["wd"][0], ma["wd"][3], mb["wd"][3]))
    sig = lambda m, kinds: [(e[1], str(e[2]), e[3] if e[1] == "DATAFLASH" else "") for e in m["ev"] if e[1] in kinds]
    for kinds, nm in ((("DATAFLASH",), "EEPROM writes"), (("EXCEPTION", "CORE_STOP", "WATCHDOG_GAP", "LATCH"), "exceptions/core/watchdog/latch")):
        if sig(ma, kinds) != sig(mb, kinds):
            L.append("  %s differ: A %d B %d  UNEXPECTED" % (nm, len(sig(ma, kinds)), len(sig(mb, kinds)))); unexpected.append("%s %s" % (scen, nm))
    for tag, m in (("A", ma), ("B", mb)):
        if m["verdict"] != "CLEAN": L.append("  side %s monitor:\n" % tag + "\n".join("    " + x for x in m["text"].splitlines()[:12]))
    if ma["verdict"] != mb["verdict"]: unexpected.append(scen + " monitor verdict")
    # faults / state
    if A["faults"] != B["faults"]:
        L.append("  faults A %s  B %s  UNEXPECTED" % (A["faults"], B["faults"])); unexpected.append(scen + " faults")
    sd = [(x, y) for x, y in zip(A["st"], B["st"]) if x[1:] != y[1:]]
    if sd:
        L.append("  EPS state/run/fault word differ at %d samples, first t+%.2f: A %s B %s  UNEXPECTED" % (
            len(sd), (sd[0][0][0] - A["c0"]) / 80e6, sd[0][0][1:], sd[0][1][1:])); unexpected.append(scen + " state")
    # RAM
    import boot
    allr = set()
    for (cya, ra), (cyb, rb) in zip(A["rams"], B["rams"]):
        d = {boot.RAM_LO + i for i in range(len(ra)) if ra[i] != rb[i]}; allr |= d
    rr = ranges(allr)
    un = [] if allow.get("ram_any") else [x for x in rr if not any(lo <= x[0] and x[1] < hi for lo, hi in ram_allow)]
    L.append("  RAM: %d bytes differ at some checkpoint, %d ranges (%d outside --allow)" % (len(allr), len(rr), len(un)))
    for lo, hi in (un if allow and not allow.get("ram_any") else rr)[:40]:
        L.append("    %s .. +%d%s" % (name(lo), hi - lo + 1, "  UNEXPECTED" if allow and not allow.get("ram_any") else ""))
    if allow and un: unexpected.append("%s RAM %d ranges" % (scen, len(un)))
    return L, unexpected


def main():
    a = sys.argv[1:]
    if a[0] == "--worker": worker(a[1], a[2], float(a[3]), float(a[4]), a[5]); return
    A, B = a[0], a[1]; scen = ["parking", "highway"]; allow = {}; out = paths.out("ab_out")
    if "--scen" in a: scen = a[a.index("--scen") + 1].split(",")
    if "--allow" in a: allow = json.load(open(a[a.index("--allow") + 1]))
    if "--out" in a: out = a[a.index("--out") + 1]
    global STRICT_T; STRICT_T = "--strict-timing" in a
    if allow.get("note"): print("spec:", allow["note"])
    os.makedirs(out, exist_ok=True)
    procs = []
    for s in scen:
        seg, st, secs = SCEN[s]
        for tag, img in (("A", A), ("B", B)):
            env, nm = side_env(img); f = os.path.join(out, "%s_%s.pkl" % (s, tag))
            procs.append(subprocess.Popen([sys.executable, __file__, "--worker", nm, seg, str(st), str(secs), f], env=env,
                                          stdout=subprocess.DEVNULL, stderr=open(f + ".log", "w")))
    for p in procs: assert p.wait() == 0, "worker failed (see %s/*.log)" % out
    print("A = %s\nB = %s" % (A, B)); unexpected = []
    for s in scen:
        RA, RB = (pickle.load(open(os.path.join(out, "%s_%s.pkl" % (s, t)), "rb")) for t in "AB")
        if s == scen[0]:
            d = [i for i in range(len(RA["img"])) if RA["img"][i] != RB["img"][i]]
            print("image: %d bytes differ in the app area 0x10000-0x5FFFF, %d ranges%s" % (len(d), len(ranges([0x10000 + i for i in d], 16)),
                  (": " + " ".join("%x-%x" % (lo, hi) for lo, hi in ranges([0x10000 + i for i in d], 16)[:12]) + (" ..." if len(ranges([0x10000 + i for i in d], 16)) > 12 else "")) if d else ""))
        L, u = compare(RA, RB, allow, s); unexpected += u
        print("[%s] %s from %.1f s, %.1f s: CAN frames A %d B %d" % (s, SCEN[s][0], SCEN[s][1], SCEN[s][2], len(RA["tx"]), len(RB["tx"])))
        print("\n".join(L) if L else "  identical")
    print("RESULT:", "PASS (no unexpected differences)" if not unexpected else "FAIL: " + "; ".join(unexpected))
    sys.exit(1 if unexpected else 0)


if __name__ == "__main__":
    main()
