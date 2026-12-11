"""Emulation-only composite: T0A-A200 chip dump (boot block 0-0x1800, loader 0x38000+, ID block 0x3A000) + a T2F app
over 0x1800-0x38000. One image patch (never for flashing): 0x1804 |= 0x80 (T0A boot's app-valid flag, tested at boot
0xF56). The boot enters the app with 'jarl 0x180C' at 0x1070; T2F's entry is 0xA000, so the harness redirects PC
0x180C -> 0xA000 (the boot byte-sums its own 0x0-0x17FF, so the boot block is not patched)."""
import sys
import _paths
DUMP=_paths.need('A9G_BOOT')
ENTRY_FROM, ENTRY_TO = 0x180C, 0xA000
def build(app_bin):
    img=bytearray(open(DUMP,'rb').read()); a=open(app_bin,'rb').read()
    img[0x1800:0x38000]=a[0x1800:0x38000]
    img[0x1804]|=0x80
    return bytes(img)
if __name__=='__main__':
    open(sys.argv[2],'wb').write(build(sys.argv[1])); print('wrote',sys.argv[2])
