# FOC Robot-Joint Servo Drive

A compact, single-axis servo controller for a robot joint. It:

- runs field-oriented control (FOC) of a BLDC/PMSM motor at **20 kHz** on
  an **STM32G474**;
- closes speed and position loops on a 14-bit magnetic encoder (AS5047P);
- is commanded over **CAN-FD** using the **CANopen CiA 402** drive profile,
  so any CANopen master or a Beckhoff TwinCAT PLC can drive it without
  custom code.

EtherCAT (CoE, same object dictionary) is the planned upgrade path.

| | |
|---|---|
| Supply | 12–48 V DC |
| Current | 10 A rms continuous, 20 A peak for 1 s (I²t) |
| Loops | current 20 kHz (≥ 1.5 kHz bandwidth), speed 5 kHz, position 1 kHz |
| Fieldbus | CANopen CiA 301/402: CSP, CSV, CST, PP, PV, homing; SDO, 4+4 dynamic PDOs, SYNC, heartbeat, EMCY |
| Protection | HW over-current trip (< 1 µs, no software), SW over-current, over/under-voltage, over-temperature, I²t, encoder fault, gate-driver fault, comms timeout, following error |
| Update | 32 KB CAN bootloader, A/B slots, CRC-32, confirm-or-rollback after 3 boots |

## Results (simulation)

These plots are produced by running the firmware's C code, both the 20 kHz
control kernel and the CiA 402 drive layer, against a Python PMSM model.
They are **simulation evidence, not hardware measurements**; scope captures
from the real board will be added during bring-up. The model is Rs 0.15 Ω,
Ls 80 µH, 7 pole pairs, J 5e-5 kg·m² on a 24 V bus. To regenerate:
`python tests/sim/run_demo.py --out docs/sim`. The full numbers are in
[docs/sim/summary.md](docs/sim/summary.md).

| Metric | Result | Target |
|---|---|---|
| Current-loop bandwidth | **1687 Hz** | ≥ 1500 Hz |
| Speed step (50 rad/s) | 3.9 % overshoot, settled within 2 % in 10 ms | – |
| Profile position move (2 rev) | 0 inc final error, 2 inc overshoot | ≤ 20 inc |
| CSP tracking (1 Hz sine, ±180°) | 5 inc max error (0.11°) | – |
| Commissioning on an unknown motor | Rs within 0.1 %, Ls within 0.5 %, pole pairs and direction correct, offset error 0.18° | – |
| Over-current reaction | bridge off in the same 50 µs ISR | < 1 PWM period |

**Current loop:** a 3 A step with the rotor locked.
![Current step](docs/sim/current_step.png)

**Speed loop:** a step to 50 rad/s, then a 0.3 Nm load step.
![Speed step](docs/sim/speed_step.png)

**Profile position:** a 2-revolution trapezoidal move.
![Position move](docs/sim/position_move.png)

**Cyclic synchronous position:** the master streams a new target every 1 ms.
![CSP tracking](docs/sim/csp_tracking.png)

**Commissioning:** Rs, Ls, pole pairs, encoder direction and offset are identified on a motor that differs from the defaults.
![Commissioning](docs/sim/commissioning.png)

**Fault reactions:** software over-current and encoder loss.
![Fault trip](docs/sim/fault_trip.png)

## Repository

```
firmware/
  control/     FOC maths, SVPWM, PI, PLL, speed/position loops, trajectory,
               calibration, servo_core (the 20 kHz kernel)        - no HAL
  canopen/     CANopen slave stack (OD, SDO, PDO, NMT, HB, SYNC, EMCY)   - no HAL
  services/    fault manager, I2t, wear-levelled flash record store    - no HAL
  app/         CiA 402 state machine, operating modes, object dictionary,
               main.c (FreeRTOS tasks + ISR glue)
  drivers/     TIM1 PWM, ADC/OPAMP, AS5047P, FDCAN, DRV8353RS, CORDIC,
               COMP over-current trip, flash, watchdog            - STM32G4 registers
  bsp/         pin map, clocks, linker scripts
  bootloader/  A/B update logic (unit-tested) + CAN bootloader
  common/      CRC-32, image header, lock-free double buffer, version
tests/
  unit/        68 host unit tests (Unity-compatible), run by ctest
  sim/         Python PMSM model + the C kernel via ctypes (model-in-the-loop)
  tools/       object dictionary <-> EDS consistency, image signing
  hil/         pytest against the real board over USB-CAN
tools/         flash_can.py, commission.py, sign_image.py, gen_eds.py, eds/
hardware/      design notes, BOM (KiCad project: build plan weeks 5-7)
docs/          architecture.md, sim/ (step-response plots + summary)
```

## Quick start

**Host build and tests** (gcc, CMake ≥ 3.20, Ninja):

```sh
cmake -B build -G Ninja
cmake --build build
ctest --test-dir build --output-on-failure
```

**Model-in-the-loop simulation.** The firmware's C kernel runs against a
PMSM model:

```sh
pip install -r tools/requirements.txt
pytest tests/sim tests/tools -v
python tests/sim/run_demo.py --out docs/sim     # plots + summary.md
```

**Firmware** (Arm GNU toolchain; CMSIS and FreeRTOS are fetched by CMake):

```sh
cmake -B build-arm -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake
cmake --build build-arm      # foc_bootloader.elf/.bin, foc_app.elf/.bin (signed)
```

Or build reproducibly in the container: `docker build -t foc-servo-build docker`.

Flash the bootloader once over SWD at 0x08000000, then the application at
0x08008000. After that, update over CAN:

```sh
python tools/flash_can.py --interface pcan --channel PCAN_USBBUS1 --node 1 build-arm/firmware/foc_app.bin
```

## Commissioning

```sh
python tools/commission.py --interface pcan --channel PCAN_USBBUS1 info
python tools/commission.py ... calibrate      # Rs, Ls, pole pairs, encoder direction + offset, then save
python tools/commission.py ... move 16384     # one revolution, profile position
python tools/commission.py ... step velocity 32768 --csv step.csv
```

Calibration is also available to any CANopen master:

1. Set mode of operation `0x6060 = -1`.
2. Write the procedures to run to `0x2020 sub1`.
3. Enable the drive, then set controlword bit 4.
4. Wait for statusword bit 12 (done), then store the parameters with
   `0x1010 sub1 = "save"`.

## PLC integration (TwinCAT 3)

1. **CAN path:** use an EL6751 CANopen master terminal. Import
   `tools/eds/foc_servo_drive.eds` and map RxPDO1/2 and TxPDO1/2 to an NC
   axis in CSP mode with a 1 ms SYNC. Note that the EL6751 is a classic
   CAN master: keep `0x2040 sub2` (bit-rate switching) at 0.
2. **EtherCAT path (v2):** add a LAN9252 over SPI, or move to an MCU with
   EtherCAT. The CiA 402 object dictionary and application layer stay the
   same.

## Status

**Done and verified on the PC:**

- All layers 3–5 (control, CANopen, CiA 402, faults, calibration) and the
  boot logic: 68 unit tests.
- Closed-loop simulation against a motor model. Simulated (not measured)
  results:
  - current-loop bandwidth ≈ 1.7 kHz;
  - speed step overshoot ≈ 4 %;
  - PP move final error ≤ 1 increment;
  - full commissioning identifies an unknown motor.
- Object dictionary ↔ EDS consistency, image signing.

**Written and compile-checked, not yet run on hardware:** the STM32G474
drivers, `main.c`, the bootloader and the linker scripts. See section 8 of
`docs/architecture.md` for the bring-up checklist.

**Not yet started:** the KiCad board (weeks 5–7), an ECDSA signature check
for updates, SDO block transfer, and EtherCAT.

See [docs/architecture.md](docs/architecture.md) for the full design: layers,
execution model, control design, fault handling, CANopen mapping and the
update protocol.

## Build plan

| Weeks | Phase | Exit criterion |
|---|---|---|
| 1–2 | Simulation + dev-kit bring-up (NUCLEO-G474RE + X-NUCLEO-IHM08M1) | Closed-loop current control on the dev kit |
| 3–4 | Firmware architecture, cascade, calibration, faults, unit tests, CI | Position step captured, CI green |
| 5–7 | Custom 4-layer PCB in KiCad, staged bring-up | Firmware runs unchanged on own board |
| 8–9 | CANopen CiA 402, EDS, bootloader, CAN flashing, TwinCAT | PLC moves the joint; update over CAN |
| 10 | HIL tests, test report, demo video, write-up | Published |
