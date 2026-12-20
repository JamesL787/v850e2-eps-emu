# v850e2-eps-emu — V850E2S EPS-controller emulator

A research emulator for a Renesas **V850E2/Fx4** automotive electric-power-steering (EPS) controller.
It boots **a firmware image that you supply** on a C instruction-set core with modelled peripherals, replays
CAN / sensor logs that you supply, and lets you check a modified build against its base before it is ever flashed
(A/B equivalence, fault monitor, stress, cycle-exact fingerprints, bootloader-reflash flow).

> **This repository contains no firmware, no calibration data, no manufacturer keys/ciphers and no vehicle logs.**
> Everything proprietary is a run-time input. Use it only on hardware and firmware you own.

## What is in the box

| path | what |
|---|---|
| `v850emu/v850_core.c`, `v850.py` | V850E2S interpreter in C (cycle counts, IRQ/EIRET, watchpoints, slowdown knob, optional C INTC/timer engine) + ctypes wrapper. Built automatically with `cc` on first import. |
| `v850emu/periph.py` | peripheral model: INTC, TAUB/TAUJ timers, ports, ADC, PWM, CRC, DMA, data-flash/FCU, ... Every behaviour that is not proven from the manual or the firmware is listed in `periph.STANDINS` / `periph.INFERENCES`. |
| `v850emu/fcn.py` | AFCAN-style CAN controller model (message buffers, history lists, inject/TX log). |
| `v850emu/boot.py`, `smoke_boot.py` | image assembly, boot runner, EEPROM/ADC stand-in seeding, per-car variable maps. |
| `tools/suite.py` | one-command regression (boot, replays + fault monitor, stress, A/B, golden, negative tests). |
| `tools/ab.py`, `faultmon.py`, `stress.py`, `golden.py`, `faultneg.py`, `run_m4.py`, `probe.py` | the individual tools. |
| `tools/flash_emu.py` | emulated reflash through the controller's own bootloader (UDS), incl. interrupted-flash recovery. Needs your own crypto module (below). |
| `accord9g/` | separate model of the 9th-gen Accord EPS controller (µPD70F3413, V850ES/FG2): boot-on-loader composite, board peripherals, LKAS serial link, K-line data-list reader, steering plant. See `accord9g/README.md`. |
| `crv2016/` | the 2015-16 CR-V EPS application (same board family) run natively on the `accord9g/` board model, with a DMA controller model. See `crv2016/README.md`. |
| `tests/test_smoke.py` | smoke test, **no firmware needed**. |
| `examples/` | env template, replay-log generator (synthetic), crypto-module template. |

## Quick start

```bash
python3 -m pip install -r requirements.txt
python3 tests/test_smoke.py            # no firmware required
```

Real runs need your own files:

```bash
export V850_IMAGE_PILOT=/path/to/full_flash_0x60000.bin     # boot+loader 0x0-0xFFFF, app 0x10000-0x5FFFF
export V850_RAMDUMP_PILOT=/path/to/ram_0xFEDFA800.bin       # RAM dump 0xFEDFA800-0xFEDFFFFF (EEPROM/ADC stand-in seeds)
export V850_DATA=/path/to/logs                              # seg*.pkl replay logs, see below
export V850_OUT=/path/to/out
python3 tools/faultmon.py seg9.pkl 27 5 pilot               # fault monitor, 5 s emulated from t=27 s
python3 tools/suite.py --ref pilot                          # emulator regression
python3 tools/suite.py build.bin --vs stock.bin --allow spec.json --car pilot   # candidate vs base
```

`<NAME>` in the env vars is the upper-cased image name (`pilot`, `pilot_port`, `ridge`, or your own — add it to
`boot.CARS` / `VARMAP` / `CODEMAP`). A candidate build is a **plain (already decoded) application payload**; give it as
`ridge:build.bin` or `build.bin` + `V850_CAR`. It replaces only the application area, as flashing does.
Run `examples/env.sh.example` for the full list of variables.

### Replay logs
A log is a pickle: a list of `(t_seconds, bus, can_address, data_bytes)` tuples (`bus` 0 = main bus). The tools expect
the signals the firmware consumes (steering angle, torque, request frames). `examples/make_replay_log.py` writes a
synthetic one so you can see the format. **Only unpickle files you created** (pickle executes code).

## What is modelled, and what is a stand-in

Modelled from the hardware manual / firmware behaviour: core instruction set and cycle counts (manual best case),
interrupt controller, timers, CAN message buffers and history lists, CRC-16 unit, DMA, data-flash programming,
watchdog echo, boot sequence up to power-up step, loader/bootloader reflash flow.

Stand-ins (see `periph.STANDINS`): EEPROM contents (seeded from your RAM dump), ADC values (from the dump), motor
plant (ideal first-order current loop — not a physical motor), inverter/phase voltages, SPI supervisor, the internal-ROM
flash library (high-level stand-in in `flash_emu.py`), torque/angle sensors (driven from the logged CAN fields).

## Limits
- Timing is optimistic: cycle counts ignore flash wait states and pipeline stalls; use margins relatively.
- No closed-loop steering plant; sensors replay logged data, so some outputs are circular with the inputs.
- Per-car variable/code maps in `boot.py` (`VARMAP`, `CODEMAP`, `FAULT_FN`, idle-loop addresses in `stress.py`)
  describe the firmware builds this was developed against; other builds need their own maps.
- The manufacturer's payload encoding and security-access algorithm are deliberately not included.
  `tools/flash_emu.py` loads them from a file you write (`examples/crypto_template.py`).
- Performance: about 2.4x real time on an Apple-silicon Mac for a full boot+replay.

## License
MIT, see `LICENSE`.
