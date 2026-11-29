"""Imported first by every tool: puts tools/ and v850emu/ on sys.path."""
import os, sys
_T = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(os.path.dirname(_T), "v850emu"), _T):
    if _p not in sys.path: sys.path.insert(0, _p)
