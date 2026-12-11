"""Synthetic T2F EEPROM images (emulation only; not from a car). Layout from the T2F app (FUN_126C0 copies EEPROM 0-0x3FF to RAM
gp+0x4950; FUN_123C0 distributes it). Guarded blocks end in a check byte = ~sum8(block). Block A (EEPROM 0xC0-0xDF, backup
0xE0-0xFF) -> RAM gp+0x59A8: 0xC0 steering offset, 0xCC-0xD3 torque-sensor learned (valid 24576-40960, else default 35250),
0xD4 u16 (FUN_D878 range check), 0xDE = calibration-done flag (-> gp+0x57C6; 0 -> FUN_D104 sets fault index 6, code
0x3101, and the power-up sequencer stops at step 1; likely the HDS torque-sensor neutral learning), 0xD8 u32 CONFIG WORD (FUN_121A8: b10 -> 0x160 TX, b9 -> 0x720-729 diag stream, b6 -> 0x421 TX,
b3 -> FUN_22DEC TX (needs b1), b12-14 mode (0/2/3/7 allowed), ...).
usage: python3 mkee.py OUT.bin [CONFIG_HEX] [LEARNED]"""
import sys, struct
def chk(b): return (~sum(b)) & 0xFF
def build(config=0, learned=0):
    ee = bytearray(0x10000)
    ee[0x09] = chk(ee[0:9])                                   # block 0x00-0x08
    a = bytearray(31); struct.pack_into('<I', a, 0x18, config); a[0x1E] = learned
    for base in (0xC0, 0xE0): ee[base:base+31] = a; ee[base+31] = chk(a)
    b = bytearray(15)                                         # block 0x140 (RAM 0x4A90) and backup 0x150
    for base in (0x140, 0x150): ee[base:base+15] = b; ee[base+15] = chk(b)
    return ee
if __name__ == '__main__':
    cfg = int(sys.argv[2], 16) if len(sys.argv) > 2 else 0; lr = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    open(sys.argv[1], 'wb').write(build(cfg, lr)); print('wrote', sys.argv[1], 'config %#x learned %d' % (cfg, lr))


def load(name):
    """EEPROM bytes for `name`: an existing file, or a synthetic image built from a name of the form
    ee_default_v1.bin / ee_cfg<CONFIG_HEX>[_cal].bin (_cal = learned flag 1)."""
    import os, re
    if os.path.exists(name): return open(name, 'rb').read()
    b = os.path.basename(name)
    if b == 'ee_default_v1.bin': return bytes(build(0, 0))
    m = re.fullmatch(r'ee_cfg([0-9a-fA-F]+)(_cal)?\.bin', b)
    if not m: raise SystemExit('no EEPROM file %s (and not an ee_cfg<hex>[_cal].bin name)' % name)
    return bytes(build(int(m.group(1), 16), 1 if m.group(2) else 0))
