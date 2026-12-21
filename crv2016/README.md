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
| aFCAN global registers (`FCANGlobal`) | set/clear-style C0GMCTRL / C0CTRL / C0IE / C0INTS; without them CAN init fails (fault 0x37) |
| resolver (`Resolver`) | sin/cos on ADC0 ch1 / ADC1 ch1, present only while the excitation is enabled (zero-calibration and amplitude checks, faults 0x0C / 0x78) |
| switched stage supply (`StageSupply`) | ADC0 ch6 follows the supply switch P2.5 (off at sequencer step 3, on after step 5; faults 0x06 / 0x3A) |
| reference cross-check (`RefMon`) | ADC0 ch5 and ADC1 ch5 read the same reference, ~4.0 V or ~2.0 V selected by P2.6 (fault 0x45) |
| drive stage and motor relay (`CrvStage`) | the `accord9g/` kick-and-echo model (kick P3.5, echo on interrupt 10, monitors P6.4 / P6.6); motor relay closed at ≥ 50 % coil PWM (0xFFFFF70C / 0xFFFFF6CC); phase taps on the motor side of the relay, pulled to ~0 V through the motor when the relay is closed and a low side is held on (relay-open tests steps 9 / 11, faults 0x21 / 0x22; relay-closed tests steps 15 / 16, faults 0x09 / 0x08); P6.4 low after stage enable until a held low side is released (step 11, fault 0x0B / 0x22) |
| timer software trigger | CTL1 b6 (EST) of the timer at 0xFFFFF6E0 starts it and always reads 0; step 21 re-arms it every tick and FUN_28B28 checks the read-back (fatal fault 0x70) |
| CAN receive (`CanRx`, `frames()`) | the `accord9g/` receive model with this application's mailbox map (mailbox = slot of the ID table at ROM 0x4C40); Honda checksum + 2-bit counter checked per frame (FUN_1F168); placeholder (zero) contents for slots 0-7, optional 0x194 LKAS frame; `run(..., feed=)` pushes frames every ms |
| monitor-MCU link (`SubLink`) | 5-byte DMA exchange on CSIB0: sequence-numbered, checksummed replies that mirror the stage monitors (faults 0x46 / 0x0D) |
| EEPROM builder (`mkee.py`) | builds a 25xx image whose 18 blocks pass their CRC-16 / inverted-sum checks (faults 0x01 / 0x02); variant and CAN-config bytes are arguments |
| EEPROM from a RAM read (`ee_from_ram.py`) | rebuilds the EEPROM image from a RAM read of a running unit (the application keeps every block mirrored in RAM) and verifies each block's own check |

## Usage

```bash
export CRV_FLASH=/path/to/eps_flash.bin   # plain flash read: boot 0x0-0x17FF, application 0x1800-0x37FFF, loader 0x38000+
export V850_OUT=/path/to/out              # optional (default ./out)
python3 crv2016/mkee.py $V850_OUT/ee.bin 1 1          # synthetic EEPROM: variant 1, CAN config 0x01 (LKAS on 0x194)
# or, from a 12 KB RAM read (0x3FF8000-0x3FFAFFF) of a running unit:
python3 crv2016/ee_from_ram.py ram.bin $V850_OUT/ee.bin
EE=$V850_OUT/ee.bin python3 crv2016/apprun.py 1500    # run 1.5 s: fault-log calls, interrupt rates, DMA transfers, CAN TX
RX=0 EE=$V850_OUT/ee.bin python3 crv2016/apprun.py 1500   # same without CAN receive (receive timeouts)
```

Vehicle speed is 0x158 bytes 4-5 (0.01 km/h, FUN_1F8C4). A non-zero speed moves the sequencer past step 13 into the
relay and current tests (steps 15-21).

`apprun.mk()` and `apprun.run()` can be imported for your own scripts.

## Status

Built on application 39990-T0A-A200, with an EEPROM rebuilt from a RAM read and the ADC levels of a running unit.

- **Parked (speed 0), CAN receive fed:** the power-up sequencer completes to step 13 (the running state) with no
  fault-log calls in a 3 s run. RAM matches the running unit in sequencer step, system state word, mode, variant, LKAS
  CAN config, monitor flags, resolver offsets, PWM duties, LKAS torque (0) and receive-timeout flags (all clear).
  Stage, phase and battery voltages are within 5 mV. CAN TX: 0x18E and 0x18F at 100 Hz, 0x421 at about 3.3 Hz.
- **Moving (speed on 0x158):** steps 14-20 pass (relay closes, relay-closed phase tests). Step 21 (FUN_1C800) enables
  the whole bridge, applies a test voltage vector (0x3FF8EDA = ROM 0x189C) and wants the bus-current reading
  ADC1 ch8 -> 0x3FF8FEA to rise to >= 2000 (fault 0x20). With the motor current model it passes and the sequencer
  reaches step 22 (running); a 3 s run at 40 km/h is fault-free with the current loop holding about 1 A.

Negative controls (each stand-in broken on purpose must bring its fault back): reference monitor stuck at 2 V → 0x45;
monitor MCU reporting P6.4 inverted → 0x0D; monitor link silent → 0x46; stage never ready → 0x22; relay welded → 0x21;
relay never closes → 0x09; one phase-current sense dead → 0x56 (sum of the three currents); bus-current
sense dead → 0x20; 0x194 with a bad checksum or a frozen counter → rejected (slot checksum-error /
counter-unchanged flags set, contents not taken). (A monitor MCU that never mirrors at all does not fault: the stage
monitors are low for fewer link frames than the 50-frame mismatch limit.)

The stand-ins are inferred from what the firmware checks, not from a schematic.

Open:

- Motor current: `MotorCurrent` is `accord9g/` `power_stage.Motor` with this board's senses (three phase currents
  ADC0 ch2 / ADC1 ch3 / ADC1 ch2, bus current ADC1 ch8) and the relay in series. Sense-to-phase wiring: the direct
  mapping (`CRV_CUR_MAP=0,1,2`) is the only one of those tried that keeps the firmware current loop stable at every
  rotor angle; the others run away (~150 A). Scaling (0.01 A per count, 20 mOhm) is assumed. No steering plant
  or torque sensor is wired yet, so the rotor does not turn.
- CAN receive contents are placeholders except vehicle speed and the 0x194 framing.
- The PWM duty DMA is modelled as an immediate compare match each time the running state re-arms the timer.
- Interrupts delivered in 1 ms chunks give a false task-overrun fault (0x2E) at about 205 ms; `run()` defaults to
  0.05 ms chunks, which do not. Not yet explained.
