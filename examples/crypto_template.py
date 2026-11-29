"""Template for tools/flash_emu.py --crypto. Fill in YOUR OWN values/algorithms; none are shipped."""
KEYS = bytes([0, 0, 0])            # 3 bytes sent with 2E F101 (the loader's decode keys)

def key_for(seed: int) -> int:     # UDS 0x27 security-access: 16-bit seed -> 16-bit key
    raise NotImplementedError

def encode(plain: bytes) -> bytes: # plain application payload -> wire bytes (same length)
    raise NotImplementedError
