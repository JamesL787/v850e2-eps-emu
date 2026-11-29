"""Smoke run: reset vector of the real EPS image on the bare core, with a permissive peripheral stub that records
every access (reads return 0 unless overridden). Reports how far execution gets, where it spins, and the
peripheral addresses touched. Not a peripheral model — M2 builds that.
  python3 smoke_boot.py [image: ridge|pilot] [max_steps]
"""
import os, sys, os, collections
import v850

HERE = os.path.dirname(os.path.abspath(__file__))


def _load_app(path):
    """plain application payload (already decrypted by the user's own tooling) -> (start, bytes)"""
    start = int(os.environ.get("V850_APP_START", "0x10000"), 0)
    return start, open(path, "rb").read()


def image(which):
    img = _image(which)
    app = os.environ.get("V850_APP")
    if app:                                  # flash model: the payload replaces the application area only
        import hashlib
        st, data = _load_app(app)
        assert st >= 0x10000 and st + len(data) <= len(img), "app range %x+%x outside the app area" % (st, len(data))
        img = img[:st] + data + img[st + len(data):]
        print("V850_APP %s (sha256 %s): app %x-%x" % (os.path.basename(app), hashlib.sha256(data).hexdigest()[:16],
              st, st + len(data)), file=sys.stderr)
    return img


def _image(which):
    """Full 0x60000-byte flash image for car `which`, from env V850_IMAGE_<WHICH> (user-supplied; never shipped)."""
    import paths
    img = bytearray(open(paths.need_env("V850_IMAGE_" + which.upper(), "your full 0x60000-byte flash image of car '%s'" % which), "rb").read())
    assert len(img) == 0x60000, "flash image must be 0x60000 bytes"
    # Some dumps read byte 0 as 0x00; the boot's own word-sum over 0x0000-0x3FFF is 0 only with 0x80 there
    # (vector 0 = jr). Restore it if the dump has that artifact.
    if img[0] == 0x00: img[0] = 0x80
    return bytes(img)


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "ridge"; maxs = int(sys.argv[2]) if len(sys.argv) > 2 else 2_000_000
    c = v850.CPU(strict=True)
    c.add_region(0, image(which), readonly=True)
    c.add_region(0xFEDE0000, b"", size=0x30000)          # generous RAM window (exact size per part: OPEN)
    acc = collections.Counter(); order = []
    def periph(a, n, w, v):
        k = (a, n, "W" if w else "R")
        if k not in acc: order.append((k, c.s.pc))
        acc[k] += 1
        return 0
    c.set_periph(periph)
    c.s.pc = 0x1080          # reset vector = jr 0x1080; dump byte 0 reads 0x00 (artifact), see PLAN.md
    pcs = collections.Counter(); chunk = 20000; done = 0
    while done < maxs:
        st = c.run(chunk); done += chunk
        pcs[c.s.pc & ~0xF] += 1
        if st != 2: break
    print("status:", c.status_str(), "pc %08x steps %d cycles %d" % (c.s.pc, c.s.steps, c.s.cycles))
    print("psw %08x sp %08x gp %08x ep %08x lp %08x" % (c.psw, c.s.r[3], c.s.r[4], c.s.r[30], c.s.r[31]))
    print("sampled pc buckets (spin check):", [("%08x" % p, n) for p, n in pcs.most_common(6)])
    print("peripheral accesses: %d distinct" % len(acc))
    for (a, n, rw), pc in order[:80]: print("  %08x %d %s x%-6d first@%08x" % (a, n, rw, acc[(a, n, rw)], pc))


if __name__ == "__main__":
    main()
