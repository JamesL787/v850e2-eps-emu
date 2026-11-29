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


if __name__ == "__main__":
    for n, f in sorted(globals().items()):
        if n.startswith("test_"): f(); print("ok", n)
    print("SMOKE PASS")
