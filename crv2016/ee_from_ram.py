"""Rebuild the CR-V EPS EEPROM image from a RAM read of a running unit: the application keeps a RAM copy of every block
it checks at power-up (buffers below, found by logging each EEPROM read). Each block is verified with its own check;
blocks that fail keep the synthetic default from mkee.py and are reported.
Usage: python3 crv2016/ee_from_ram.py RAM.bin OUT_EE.bin   (RAM.bin = 0x3FF8000-0x3FFAFFF; needs CRV_FLASH for the CRC table)"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, '..', 'accord9g')); sys.path.insert(0, HERE)
import mkee
RAM_BASE = 0x3FF8000
BUF = {0x000: (0x3FF950C, 0x60), 0x060: (0x3FF956C, 0x20), 0x080: (0x3FF958C, 0x20), 0x0A0: (0x3FF95AC, 0x20),
       0x0C0: (0x3FF95CC, 0x20), 0x0E0: (0x3FF95EC, 0x20), 0x100: (0x3FF960C, 0x10), 0x110: (0x3FF961C, 0xA0),
       0x1B0: (0x3FF96BC, 0x50), 0x200: (0x3FF970C, 0xA0), 0x2A0: (0x3FF97AC, 0x20), 0x2C0: (0x3FF97CC, 0x20),
       0x2E0: (0x3FF97EC, 0x20), 0x300: (0x3FF980C, 0x20), 0x320: (0x3FF982C, 0x10), 0x330: (0x3FF983C, 0xB0),
       0x3E0: (0x3FF98EC, 0x10), 0x3F0: (0x3FF98FC, 0x10)}


def build(ram, flash):
    crc = mkee.crc_fn(flash); img = bytearray(mkee.build(flash)); report = []
    pairs = {a: n for a, n in mkee.CRC_PAIRS}; sums = dict(mkee.SUM_BLOCKS)
    for ea, (ra, n) in sorted(BUF.items()):
        blk = ram[ra - RAM_BASE:ra - RAM_BASE + n]
        if ea in pairs:
            h = pairs[ea]; ok = all(crc(blk[o:o + h]) == 0 for o in (0, h))
        else:
            m = sums[ea]; s = sum(blk[i] | blk[i + 1] << 8 for i in range(0, m - 2, 2)) & 0xFFFF
            ok = (s ^ 0xFFFF) == (blk[m - 2] | blk[m - 1] << 8)
        if ok: img[ea:ea + n] = blk
        report.append((ea, n, ok, any(blk)))
    return bytes(img), report


if __name__ == '__main__':
    import _paths
    ram = open(sys.argv[1], 'rb').read(); assert len(ram) == 0x3000, 'expect 12 KB RAM read 0x3FF8000-0x3FFAFFF'
    img, rep = build(ram, open(_paths.need('CRV_FLASH'), 'rb').read())
    for ea, n, ok, nz in rep: print('  0x%03X len 0x%02X  %s' % (ea, n, 'from RAM' if ok else 'CHECK FAILS -> synthetic default' + ('' if nz else ' (all zero)')))
    open(sys.argv[2], 'wb').write(img); print('wrote', sys.argv[2], '%d/%d blocks from RAM' % (sum(r[2] for r in rep), len(rep)))
