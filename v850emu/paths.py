"""Run-time locations. Nothing proprietary ships with this package: firmware images, RAM dumps and CAN logs are
supplied by the user through environment variables / CLI arguments.

  V850_DATA   directory holding your replay logs (default ./data), e.g. seg9.pkl
  V850_OUT    directory for tool outputs (default ./out)
  V850_IMAGE_<NAME>    full 0x60000-byte flash image (boot+loader 0x0-0xFFFF, application 0x10000-0x5FFFF) for car <NAME>
  V850_RAMDUMP_<NAME>  RAM dump of that car (0xFEDFA800-0xFEDFFFFF) used for EEPROM / ADC stand-in seeding
  V850_APP    plain (already decrypted) application payload that replaces the application area (see smoke_boot.py)
  V850_APP_START  load offset of V850_APP in the flash image (default 0x10000)
  V850_STOCK_APP_<NAME>  baseline application payload used by suite.py build mode
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.abspath(os.environ.get("V850_DATA", os.path.join(os.getcwd(), "data")))
OUT = os.path.abspath(os.environ.get("V850_OUT", os.path.join(os.getcwd(), "out")))


def data(*p):
    return os.path.join(DATA, *p)


def out(*p):
    d = os.path.join(OUT, *p[:-1]) if p[:-1] else OUT
    os.makedirs(d, exist_ok=True)
    return os.path.join(OUT, *p)


def need_env(name, what):
    v = os.environ.get(name)
    if not v or not os.path.exists(v):
        raise SystemExit("set %s to %s (the package ships no firmware; see README)" % (name, what))
    return v
