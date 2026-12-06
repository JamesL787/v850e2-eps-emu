"""UDS requests to the emulated TVA EPS over FCN0 (0x18DA30F1 -> replies on 0x18DAF130, single-frame ISO-TP)."""
import sys, os
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import tvaboot as t
REQ, RSP = 0x18DA30F1, 0x18DAF130
def send(c, p, payload, wait_s=0.05):
    """send one single-frame request, run wait_s, return the replies (data bytes) seen on RSP"""
    n0 = len(p.fcn0.tx_log)
    p.fcn0.inject(REQ, bytes([len(payload)]) + bytes(payload) + b"\0" * (7 - len(payload)), ext=True)
    end = c.s.cycles + wait_s * t.CPU_HZ
    while c.s.cycles < end: t.run(c, 2e5, p)
    return [e[3] for e in p.fcn0.tx_log[n0:] if e[1] == RSP]
def clear_dtcs(c, p):
    r1 = send(c, p, [0x10, 0x03]); r2 = send(c, p, [0x14, 0xFF, 0xFF, 0xFF], 0.3)
    return r1, r2
