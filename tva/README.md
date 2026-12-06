# tva/ — V850E2/Px4 (V850E2M) EPS controller model

A second, separate controller model next to the Fx4 one in `v850emu/`: a Renesas **V850E2/Px4** (uPD70F3508,
two V850E2M cores in lockstep) electric-power-steering controller. It reuses only the C core
(`v850emu/v850_core.c` + `v850.py`); the peripherals are modelled here, in `tvaboot.py`.

> Like the rest of this repository, `tva/` contains **no firmware, no calibration data, no manufacturer
> keys/ciphers and no vehicle logs**. Images, data-flash dumps and drive logs are run-time inputs you supply.
> Use it only on hardware and firmware you own.

## Core additions (in `v850emu/`, opt-in)

The Px4 images need a few V850E2M features the Fx4 model never touched. All are additive; the Fx4 model behaves as
before (`tests/test_smoke.py`):

- `SYSCALL` (vector via SCBP/SCCFG) and the exception-handler switching registers (`v850.eh()` reads
  EH_BASE / EH_CFG / SW_BASE / SW_CFG).
- System-register banks other than 0 / 0x10 / 0x11: `cpu.set_xbanks(True)` gives them storage. Off by default.
- The V850E2M FPU subset the images use (single/double arithmetic, conversions, compare/condition, fused
  multiply-add). `python3 tva/test_fpu.py` unit-tests it (no firmware needed).

## Files

| file | what |
|---|---|
| `tvaboot.py` | cold-boot runner and peripheral model: memory map, data-flash with ID-tag window, timer arrays TAUA, TSG2 PWM timers, OSTM, PIC simultaneous start, DCRA CRC unit, CSIH external chip, ADC stand-ins, FCN CAN (shares `v850emu/fcn.py`), resolver/angle sensor, motor electrical model (`MotorElectrical`). Every guessed behaviour is listed in `STANDINS`. |
| `replay.py` | replays every EPS-bus frame of a recorded drive that the EPS does not send itself into the CAN model at its logged time; compares the emulated EPS TX with the car's. |
| `plant.py` | kinematic plant (sensors follow the car's recorded angle) and, with `TVA_CLOSED=1`, `ClosedPlant`: a one-mass handwheel plant driven by the emulated motor torque and the recorded driver torque, with optional stick-slip friction. |
| `rplant.py` | fits the closed-loop plant from open-loop runs (`plant.py` with `TVA_MOTOR=1` logs the motor torque). `rplant_fit5.json` is an example fit. |
| `ab.py` | A/B harness: several images closed loop on the same windows and plant, scored side by side (tracking error, lag, motor torque, final state and faults). |
| `status.py`, `faults.py` | EPS state, event and fault-status dump after a run; fault-report hook with names read from **your** image. |
| `uds.py` | minimal diagnostic client over the CAN model (session control, clear DTCs). No security access. |
| `trace.py` | step-trace the last N instructions before a stop. |
| `svd.py` | address -> register name from a CMSIS-SVD file you provide (`TVA_SVD`); optional. |
| `eiint_px4.json` | interrupt channel -> name table (from the HW manual). |
| `roadtest/chatter.py` | motor-torque chatter metric (2-15 Hz band) over `ab.py` / `plant.py` outputs. |
| `test_fpu.py` | FPU unit test, no firmware. |

## Inputs

```bash
export TVA_CODE=/path/to/code_flash_1MB.bin       # boot + application, 0x0-0xFFFFF
export TVA_DATA=/path/to/data_flash_64KB.bin      # on-disk layout: each 4-byte data word followed by a 4-byte tag
export TVA_APP=/path/to/plain_app_payload.bin     # optional: plain (decoded) payload ...
export TVA_APP_START=0x...                        # ... loaded at this offset over TVA_CODE, as flashing does
export OPENPILOT=/path/to/openpilot               # to read rlogs once (cached); or pass extracted .pkl files
export TVA_RLOGS=/path/to/rlogs                   # ab.py looks up route stems here
export TVA_SVD=/path/to/px4.svd                   # optional, register names in traces
export V850_OUT=/path/to/out                      # outputs + rlog cache (TVA_CACHE overrides the cache dir)
```

An extracted route is a pickle `{"frames": [(logMonoTime_ns, address, bytes)], "meta": {...}, "events": [...]}`
(`replay.EXTRACT` shows exactly what is read from the rlog). **Only unpickle files you created.**

## Usage

```bash
python3 tva/tvaboot.py 2e8                                     # cold boot, peripheral access log, final state
python3 tva/replay.py ROUTE_rlog.zst 10 30                     # 10 s from t=30 s of a drive, TX compare
TVA_MOTOR=1 python3 tva/plant.py ROUTE_rlog.zst 30 30 out.csv  # open loop, logs motor torque (out.csv.motor.pkl)
python3 tva/rplant.py fit out.csv.motor.pkl ...                # fit a plant -> $V850_OUT/rplant_fit.json
python3 tva/ab.py --img ref=/path/ref.code.bin --img new=/path/new.code.bin \
    --win ROUTE_STEM:30:30 --win OTHER_STEM:4:30 --plant tva/rplant_fit5.json
python3 tva/roadtest/chatter.py $V850_OUT/tva_ab
```

`ab.py` has **no built-in windows**: pass `--win ROUTE:START:SECS` (repeatable) or a JSON file
`[[route, start_s, secs], ...]` with `--wins` / `TVA_AB_WINS`. Name images with a stock torque 0xE4 interface with
`--torque NAME` (their angle-tracking numbers are not comparable).

### Knobs (environment)

| var | default | meaning |
|---|---|---|
| `TVA_MOTOR` | 0 | motor electrical model (d/q currents, torque) |
| `TVA_CLOSED` | 0 | closed-loop plant (needs `TVA_MOTOR=1`) |
| `TVA_CL_T0` | 6.0 | seconds the rotor follows the recorded angle before the plant takes over |
| `TVA_PLANT_JSON` | `tva/rplant_fit5.json` | plant parameters; `TVA_PL_<NAME>` overrides one (`G C d k0 k2 k3 b kt sgn`) |
| `TVA_PL_Fs`, `TVA_PL_Fc` | 0 | stick-slip friction (static / kinetic, motor-Nm equivalent); 0 = viscous-only plant, bit-identical |
| `TVA_V3` | 0 | rewrite recorded 0xE4 frames as an angle-protocol sender would (`TVA_V3_WAIT`, `TVA_V3_STANDBY`) |
| `TVA_CLEAR` | 1 | clear DTCs over UDS before the drive traffic starts |
| `TVA_NEUTRAL` | 1 | stand-in: mark the stored steering neutral valid (see `STANDINS`) |
| `TVA_TAG` | data | data-flash ID-tag window: `raw` / `inv` / `data` (derived) |
| `TVA_CPU_HZ`, `TVA_PCLK_HZ` | 160 M / 80 M | clocks |

Other `TVA_*` variables in `tvaboot.py` / `plant.py` are documented where they are read.

## Stand-ins and limits

- Every peripheral starts as write-back storage; behaviour exists only where the code was seen to depend on it.
  `tvaboot.STANDINS` lists each guess and the evidence for it. The external chip on CSIH0 is a minimal register
  file; inverter, phase voltages and power stage are not modelled.
- The closed-loop plant is one mass on the handwheel-angle scale, fitted to your own drives; it is a comparison tool
  (same plant for every image), not a vehicle model.
- Function / RAM addresses used by hooks and status readers (`FUN_xxxx`, `gp-0x...`) describe the image this was
  developed against; other builds need their own.
- Not included on purpose: firmware build/patch tooling, payload encoding, security access, SVD files and vendor
  manuals, logs and fits from specific drives.
