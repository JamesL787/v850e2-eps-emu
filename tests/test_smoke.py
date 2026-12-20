"""Smoke test: needs NO firmware. Exercises the C core, the CAN controller model and the path helpers.
  python3 tests/test_smoke.py        (or: python3 -m pytest tests)"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "v850emu"))
import v850, fcn, paths


def test_core_runs_handwritten_code():
    # mov 5,r10 ; add 3,r10   (V850 format II, little-endian halfwords)
    code = bytes([0x05, 0x52, 0x43, 0x52])
    c = v850.CPU(strict=True)
    c.add_region(0, code + b"\0" * 60, readonly=True)
    c.add_region(0xFEDE0000, b"", size=0x1000)
    c.s.pc = 0
    c.step(); c.step()
    assert c.s.r[10] == 8, "r10=%d" % c.s.r[10]
    assert c.s.pc == 4 and c.s.steps == 2 and c.s.cycles >= 2


def test_core_ram_roundtrip():
    c = v850.CPU(strict=True)
    c.add_region(0xFEDE0000, b"", size=0x1000)
    c.write(0xFEDE0010, 4, 0xDEADBEEF)
    assert c.read(0xFEDE0010, 4) == 0xDEADBEEF and c.read(0xFEDE0010, 1) == 0xEF


def test_can_controller_model_constructs_and_drops_unconfigured_rx():
    class P:  # minimal peripheral stand-in
        handlers = []
        class c:  # noqa: N801
            class s: cycles = 0
    f = fcn.FCN(P(), 0xFF480000, "FCN0")
    assert f.inject(0x123, b"\1\2\3") is None        # no receive buffer configured -> dropped
    assert f.rx_drop == 1 and f.tx_log == []


def test_missing_firmware_gives_clear_error():
    os.environ.pop("V850_IMAGE_NOSUCH", None)
    try:
        paths.need_env("V850_IMAGE_NOSUCH", "x")
    except SystemExit as e:
        assert "V850_IMAGE_NOSUCH" in str(e)
    else:
        raise AssertionError("expected SystemExit")


def _xii(op, a):
    """run one format-XII op (reg2 = r10 -> reg3 = r11) on value a; returns (r11, CY, Z, S, OV)"""
    h1, h2 = (10 << 11) | 0x7E0, (11 << 11) | op
    c = v850.CPU(strict=True)
    c.add_region(0, bytes([h1 & 0xFF, h1 >> 8, h2 & 0xFF, h2 >> 8]) + b"\0" * 60, readonly=True)
    c.add_region(0xFEDE0000, b"", size=0x1000)
    c.s.pc = 0; c.s.r[10] = a; c.step()
    psw = c.psw
    return c.s.r[11], psw >> 3 & 1, psw & 1, psw >> 1 & 1, psw >> 2 & 1


def test_bsw_bsh_hsw():
    assert _xii(0x340, 0x12345678) == (0x78563412, 0, 0, 0, 0)       # BSW
    assert _xii(0x342, 0x12345678) == (0x34127856, 0, 0, 0, 0)       # BSH
    assert _xii(0x344, 0x12345678) == (0x56781234, 0, 0, 0, 0)       # HSW
    assert _xii(0x340, 0x00FF00FF)[:3] == (0xFF00FF00, 1, 0)          # zero byte -> CY
    assert _xii(0x342, 0x123400FF)[:3] == (0x3412FF00, 1, 0)          # BSH: zero byte in the low halfword -> CY
    assert _xii(0x342, 0xFFFF0000)[:3] == (0xFFFF0000, 1, 1)          # BSH: Z/CY from the low halfword only
    assert _xii(0x344, 0x00008000)[:4] == (0x80000000, 1, 0, 1) # zero halfword -> CY, S = MSB


if __name__ == "__main__":
    for n, f in sorted(globals().items()):
        if n.startswith("test_"): f(); print("ok", n)
    print("SMOKE PASS")
