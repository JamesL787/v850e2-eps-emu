# accord9g/ — 9th-gen Accord EPS controller model (V850ES/FG2)

A third controller model next to the Fx4 one in `v850emu/` and the Px4 one in `tva/`: the electric-power-steering
controller of the 2013-17 Honda Accord (39980 board family, Renesas **µPD70F3413**, V850ES/FG2, 64 MHz). The same
application layout is used by the T2F (4-cyl) and T2G (V6) software. It reuses only the C core (`v850emu/v850_core.c` +
`v850.py`); the board peripherals are modelled here.

> Like the rest of this repository, `accord9g/` contains **no firmware, no calibration data, no manufacturer keys/ciphers
> and no vehicle logs**. Boot/loader and application images, and any drive data, are run-time inputs you supply.
> The composite image `mkemu.py` builds is for emulation only. **Never flash it.**

## How it boots

The application is laid over a boot/loader image of the same board family (`mkemu.py`: app range 0x1800-0x38000, plus one
emulation-only flag so the boot accepts it). `bootrun.py` runs the boot to the application entry (0xA000), logging every
check it has to override. The application then runs its own init, power-up sequencer and control loop on the core.

## Files

| file | what |
|---|---|
| `_paths.py` | run-time inputs (env, below); builds and caches the composite image under `$V850_OUT`. |
| `mkemu.py`, `bootrun.py`, `smoke_fg2.py` | composite image; boot runner with logged overrides; permissive peripheral stub (26-bit space, 0xFFFFxxxx aliases RAM). |
| `emu.py` | board harness: RAM 0x3FF0000-0x3FFF000, CSIB + 25xx SPI EEPROM, timer stand-ins; other registers read back their last write. |
| `eeprom25.py`, `mkee.py` | 25xx EEPROM model; **synthetic** EEPROM images (check bytes, config word, learned flag), built on demand from names like `ee_cfg044b_cal.bin`. |
| `irq.py` | interrupt delivery and timer ticks (0.25 ms control tick). |
| `can_rx.py`, `can_fg2.py` | CAN RX (Honda checksum/counter, per-buffer overwrite, typical rates) and message-buffer TX model. |
| `lkas_serial.py` | the camera-to-EPS LKAS link: 9600-baud UART 4-byte frames (frame builder, RX pacing, TX capture). |
| `sub_cpu.py` | stand-in for the on-board monitor microcontroller on UART0 (echoes what the app checks; not a model of its firmware). |
| `power_stage.py` | power-stage / motor-position / engine-pulse stand-ins; optional motor-off windows and kick-echo drop for watchdog studies. |
| `steer2m.py`, `clarity_plant2.py` | two-mass steering plant (wheel, column, rack, friction) driven by the emulated motor current. |
| `benchrun.py` | full bench: boot, CAN feed, LKAS serial, power stage, plant; `setup()` returns all handles. |
| `replay.py` | closed-loop replay of a recorded LKAS window from YOUR drive (`$A9G_ROUTE_FIT`). |
| `kline_datalist.py` | scan-tool stand-in on the K-line: wake-up + fast-init, then data-list table reads (`C4 05 71 tt`), replies printed. |
| `faults.py` | lists every fault-log call (fault index in r6) and the shutdown, with timestamps. |
| `irqrun.py`, `lkasrun.py`, `seqrun.py`, `apprun.py`, `longrun.py`, `steptrace.py`, `xref.py` | run N ms / scripted LKAS torque / power-up sequencer trace / access census / long run / step trace / `jarl` cross-references. |

Every guessed behaviour is marked as a stand-in where it is defined. Addresses quoted in comments (fault-log 0x12C0C,
shutdown 0x16314, RAM offsets from gp = 0x3FF4000) are for the application version the model was built on; check them
against your image.

## Inputs

```bash
export A9G_BOOT=/path/to/boot_loader_flash.bin   # plain flash of a board of this family: boot 0x0-0x17FF, loader 0x38000+, ID 0x3A000
export A9G_APP=/path/to/plain_app_image.bin      # plain (decoded) application image, flat; 0x1800-0x38000 is used
# optional
export A9G_IMAGE=/path/to/composite.bin          # a composite built earlier with mkemu.py (skips A9G_BOOT / A9G_APP)
export A9G_ROUTE_FIT=/path/to/fit_dir            # replay.py: fit_grid.npz (100 Hz arrays v, lkas, ang, rate, tq) + plant_fit.json
export V850_OUT=/path/to/out                     # composite cache and run outputs (default ./out)
```

## Usage

```bash
python3 accord9g/bootrun.py                      # boot to the app entry, list the logged overrides
python3 accord9g/faults.py                       # run until the first shutdown, list fault-log calls
python3 accord9g/kline_datalist.py               # read every data-list table over the K-line, like a scan tool
python3 accord9g/kline_datalist.py 1             # same while an angle target is swept on 0xE4 (modified images)
EE=ee_cfg044b_cal.bin KPH=20 python3 accord9g/lkasrun.py   # scripted LKAS serial torque at 20 km/h
```
