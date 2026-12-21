"""Synthetic 25xx EEPROM image for the CR-V application: every block the application checks at power-up gets a valid
check word over zero (or caller-supplied) data. No real EEPROM content ships here; a read of your own part is better.

Block map (application 39990-T0A-A200, found by logging each EEPROM block read and the check applied to it):
  CRC16 pairs (two copies, each copy ends in a CRC that leaves a zero residue; table at ROM 0x23DC, init 0xFFFF):
      0x000+0x030 (0x30 each), 0x060+0x070 (0x10 each), 0x080+0x090 (0x10 each)
  inverted-sum blocks (last halfword = ~(sum of the preceding little-endian halfwords)):
      0x0A0 0x0C0 0x0E0 (0x20), 0x100 (0x10), 0x110 (0xA0), 0x1B0 (0x50), 0x200 (0xA0), 0x2A0 0x2C0 0x2E0 0x300 (0x20),
      0x320 (0x10), 0x330 (0xB0), 0x3E0 (0x10), 0x3F0 (0x0C checked of 0x10)
Block 0x060 (copy at 0x070) contents the application range-checks / uses:
  byte 0  variant index, accepted 1..5 (0 = rejected, fault 0x01); selects calibration rows. UNKNOWN for a given car.
  byte 1  CAN configuration: b0 = LKAS fitted (RX 0x194, TX 0x18F), b1 = drop RX 0x091/0x156/0x1EA/0x1A4,
          b7 = add RX 0x1B0/0x13C/0x1A6 (slot table ROM 0x4C40: ID, 0x4C90 direction 1 RX / 2 TX, 0x4CB8 RX handler)
Usage: python3 crv2016/mkee.py OUT.bin [variant=1] [cancfg=0x01]   (needs CRV_FLASH for the CRC table)"""
import os, sys
CRC_PAIRS = [(0x000, 0x30), (0x060, 0x10), (0x080, 0x10)]
SUM_BLOCKS = [(0x0A0, 0x20), (0x0C0, 0x20), (0x0E0, 0x20), (0x100, 0x10), (0x110, 0xA0), (0x1B0, 0x50), (0x200, 0xA0),
              (0x2A0, 0x20), (0x2C0, 0x20), (0x2E0, 0x20), (0x300, 0x20), (0x320, 0x10), (0x330, 0xB0), (0x3E0, 0x10),
              (0x3F0, 0x0C)]
SIZE = 0x400


def crc_fn(flash):
    tab = [flash[0x23DC + 2 * i] | flash[0x23DC + 2 * i + 1] << 8 for i in range(256)]
    def crc(b):
        v = 0xFFFF
        for x in b: v = ((v & 0xFF) << 8) ^ tab[(v >> 8) ^ x]
        return v
    return crc


def build(flash, data=None, variant=1, cancfg=0x01):
    img = bytearray(data or b'\x00' * SIZE); img += b'\x00' * (SIZE - len(img)); crc = crc_fn(flash)
    if data is None: img[0x60] = img[0x70] = variant; img[0x61] = img[0x71] = cancfg
    for a, n in CRC_PAIRS:
        for base in (a, a + n):
            v = crc(img[base:base + n - 2])                  # residue 0 <=> appended big-endian CRC
            img[base + n - 2:base + n] = bytes([v >> 8, v & 0xFF])
            assert crc(img[base:base + n]) == 0
    for a, n in SUM_BLOCKS:
        s = sum(img[i] | img[i + 1] << 8 for i in range(a, a + n - 2, 2)) & 0xFFFF
        img[a + n - 2:a + n] = (s ^ 0xFFFF).to_bytes(2, 'little')
    return bytes(img)


if __name__ == '__main__':
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'accord9g'))
    import _paths
    a = sys.argv[1:]; v = int(a[1], 0) if len(a) > 1 else 1; cfg = int(a[2], 0) if len(a) > 2 else 0x01
    open(a[0], 'wb').write(build(open(_paths.need('CRV_FLASH'), 'rb').read(), variant=v, cancfg=cfg))
    print('wrote %s (variant %d, CAN config 0x%02X)' % (a[0], v, cfg))
