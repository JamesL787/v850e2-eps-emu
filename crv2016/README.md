# crv2016/ — 2015-16 CR-V EPS application on the accord9g/ board model

The 2015-16 Honda CR-V electric-power-steering controller is on the same board family as the 9th-gen Accord one
(39980 board, Renesas **µPD70F3413**, V850ES/FG2). `accord9g/` already boots the Accord application on a boot/loader of
this family; `crv2016/` runs the CR-V's **own** boot and application natively on the same board model. Nothing is
composited and no boot check is overridden.

> No firmware, calibration data, keys or vehicle logs ship here. The flash image is a run-time input you supply.

## What it adds to accord9g/

Everything not listed here is the `accord9g/` harness unchanged (RAM, CSIB + 25xx EEPROM, CAN buffers, interrupt
delivery, timer stand-ins).

| addition | why |
|---|---|
| interrupt vectors | sources 10, 14 (ADC end), 73 (control tick), 76 routed to this application's handler stubs |
| two clock cross-check stand-ins | power-up checks that poll a timer's interrupt flag and require the count to land in a window |
| DMA controller model (`DMA`) | the application moves the three motor PWM duties from RAM to the timer compare registers by DMA channel 0 (trigger INTTZ1CM), and checks the DMA registers at power-up and periodically |
| BSW / BSH / HSW in the core | used by the application's CPU self-test (`v850emu/v850_core.c`, test in `tests/test_smoke.py`) |

## Usage

```bash
export CRV_FLASH=/path/to/eps_flash.bin   # plain flash read: boot 0x0-0x17FF, application 0x1800-0x37FFF, loader 0x38000+
export V850_OUT=/path/to/out              # optional (default ./out)
python3 crv2016/apprun.py 1500            # run 1.5 s: fault-log calls, interrupt rates, DMA transfers, CAN TX
```

`apprun.mk()` and `apprun.run()` can be imported for your own scripts.

## Status

Built on application 39990-T0A-A200. It passes every power-up self-test and enables interrupts at about 227 ms. In a
1.5 s run there is no fatal stop, and the control tick and ADC interrupts both run at about 3.9 kHz.

Open:

- Four non-fatal fault-log calls (0x01, 0x02 at about 199 ms; 0x37 at 225 ms; 0x57 at 233 ms). These are sensor,
  supply and monitor-link plausibility checks; the `accord9g/` power-stage and sub-CPU stand-ins are not yet mapped to
  this application's addresses.
- No CAN transmission yet.
- The PWM timer is not run continuously, so the duty DMA fires only during the power-up check.
- Interrupts delivered in 1 ms chunks give a false task-overrun fault (0x2E) at about 205 ms; `run()` defaults to
  0.05 ms chunks, which do not. Not yet explained.
