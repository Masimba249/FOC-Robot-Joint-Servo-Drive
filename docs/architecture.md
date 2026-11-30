# Architecture

This document describes how the firmware implements the drive specification:
a single-axis FOC servo drive for a robot joint, STM32G474, 20 kHz current
loop, CANopen CiA 402 over CAN-FD.

## 1. Layers

Each layer calls only the one below it. Layers 3–5 have no hardware
includes and are compiled and tested on the PC.

| Layer | Directory | Contents | Hardware? |
|---|---|---|---|
| 5 Application | `firmware/app/` | `cia402.c` state machine, `drive.c` operating modes, `params.c`, `co_app.c` object dictionary, `main.c` (target glue) | No (except `main.c`) |
| 4 Services | `firmware/canopen/`, `firmware/services/` | CANopen stack (OD, SDO, PDO, NMT, heartbeat, SYNC, EMCY), fault manager, I²t, flash record store | No |
| 3 Control | `firmware/control/` | Clarke/Park, SVPWM, PI, current loop, PLL observer, speed/position loops, trajectory, calibration, `servo_core.c` (the ISR kernel) | No |
| 2 Drivers / BSP | `firmware/drivers/`, `firmware/bsp/` | TIM1 PWM, ADC + OPAMP, AS5047P, FDCAN, DRV8353RS, CORDIC, COMP/DAC over-current trip, flash, IWDG, linker scripts | Yes |
| 1 HAL / CMSIS | fetched by CMake | ST CMSIS device + core headers, startup, FreeRTOS kernel | Yes |

The drivers use CMSIS register definitions directly rather than the ST HAL,
which keeps the ISR path short and explicit.

## 2. Execution model

| Context | Rate | Priority | Work | Code |
|---|---|---|---|---|
| ADC1/2 injected end-of-sequence ISR | 20 kHz | NVIC 0 | read currents and angle, `core_step()`: Clarke/Park, PI d/q, inverse Park, SVPWM, duty write; speed loop every 4th call | `main.c: ADC1_2_IRQHandler`, `servo_core.c` |
| TIM1 break | event | NVIC 0 | bridge is already off (hardware); latch the fault | `pwm_tim1.c` |
| FDCAN1 RX | event | NVIC 5 | copy frame to an RTOS queue | `fdcan.c` |
| `task_motion` | 1 kHz | RTOS high | `drive_step()`: CiA 402, modes, position loop, trajectory, homing | `drive.c` |
| `task_canopen` | 1 kHz + events | RTOS above normal | CANopen stack, EMCY, comms supervision | `co_app.c`, `co_core.c` |
| `task_supervisor` | 100 Hz | RTOS normal | NTC, gate-driver nFAULT, watchdog (kicked only if motion and CANopen tasks are alive) | `main.c` |
| `task_diag` | 50 Hz | RTOS low | LED, CPU load, parameter save | `main.c` |

**Lock-free data exchange.** The ISR and the tasks share data only through
`dbuf_t` (`firmware/common/dbuf.h`): a double buffer with a sequence
counter. The writer never blocks. A reader that was interrupted by the
writer sees the counter change and copies again. The 20 kHz loop therefore
never takes a lock.

Four buffers are used:

- setpoints: motion → ISR
- telemetry: ISR → motion and CANopen
- master command: CANopen → motion
- drive status: motion → CANopen

**Interrupt masking.** FreeRTOS critical sections only raise BASEPRI to
priority 5, so they never delay the control ISR. The one place that must
exclude the ISR (applying new gains, done only while the bridge is off)
uses PRIMASK for a few microseconds.

**CCM SRAM.** The control kernel (`servo_core`, `foc`, `svpwm`, `pi`,
`observer`, `cascade`, `calib`, `foc_math`) and the ISR are placed in the
32 KB CCM SRAM by the linker script. They run with zero wait states and do
not stall while flash is being programmed.

## 3. Control

```
 pos* ──►(P + vel FF)──► ω* ──►(PI + accel FF, LPF)──► iq* ──►(PI d/q + decoupling)──► SVPWM ──► TIM1
  1 kHz  task_motion          5 kHz in ISR                   20 kHz in ISR
            ▲                        ▲                            ▲
        position (multi-turn) ── PLL speed observer ── AS5047P angle     ADC currents (3 shunts)
```

- **Current loop** (`foc.c`): PI controllers designed by pole-zero
  cancellation, with Kp = L·ωc and Ki = R·ωc at ωc = 2π·1.5 kHz. The
  controller also has:
  - d/q decoupling feed-forward: −ω·Lq·iq on d, and ω·(Ld·id + ψ) on q;
  - a voltage-circle limit, d axis first, at 95 % of Vbus/√3;
  - conditional-integration anti-windup.
- **SVPWM** (`svpwm.c`): min/max zero-sequence injection, which is
  equivalent to sector SVPWM, with a linear range up to Vbus/√3.
- **Current reconstruction**: the phase with the largest duty has the
  shortest low-side on-time, so its sample is replaced by −(sum of the
  other two).
- **Speed loop** (`cascade.c`): a PI with a low-pass filter on the speed
  estimate and acceleration feed-forward (J/Kt), run every 4th ISR call.
  `speed_ctrl_tune()` sets the gains from inertia, Kt and the target
  bandwidth.
- **Position loop** (`drive.c` + `cascade.c`): P control with velocity
  feed-forward. The feed-forward comes from the trajectory in PP mode, and
  from the target difference plus 0x60B1 in CSP mode.
- **Observer** (`observer.c`): a type-2 PLL on the encoder angle. Positions
  are tracked by a 32-bit multi-turn accumulator in CiA 402 increments
  (16384 per revolution).
- **Trajectory** (`trajectory.c`): an online trapezoidal profile. It starts
  from any position and velocity, so a new target can be accepted
  mid-move. Positions are stored relative to an integer origin, so float
  precision does not limit move length.

### Calibration (`calib.c`, CiA 402 mode −1)

| Step | Method |
|---|---|
| Rs | DC current at two levels on the d axis: R = ΔV/ΔI. Using the difference cancels dead-time voltage error. |
| Ls | d-axis voltage pulses: L = (∫V dt − R∫i dt)/Δi, averaged over 8 pulses. The pulse voltage adapts to the measured Rs. |
| Pole pairs and encoder direction | Rotate the current vector one electrical revolution and measure the mechanical rotation. |
| Encoder offset | Lock the rotor on the d axis and take the vector mean of the measured electrical angle. |

The results are written into the parameters. `0x1010` then saves them to
flash.

### Simulated performance

`tests/sim` runs the same C code against a Python PMSM model.
`run_demo.py` writes the results to `docs/sim/summary.md`. These are
simulation results, not hardware measurements:

| Metric | Simulated | Target |
|---|---|---|
| Current-loop bandwidth | ≈ 1.69 kHz | ≥ 1.5 kHz |
| Speed step overshoot (50 rad/s) | ≈ 4 % | – |
| PP move final error (2 rev) | ≤ 1 inc | ≤ 20 inc |
| CSP tracking error, 1 Hz ½-turn sine | ≈ 5 inc (0.1°) | – |

Plots of each result are in [`docs/sim/`](sim/) and embedded in the
[README](../README.md#results-simulation): `current_step.png`,
`speed_step.png`, `position_move.png`, `csp_tracking.png`,
`commissioning.png` and `fault_trip.png`.

## 4. Fault handling

**Hardware path.** COMP1/2/4 compare the amplified phase currents with
DAC3 thresholds. Their outputs drive the TIM1 break input, which switches
off all outputs in hardware. The idle state is all FETs off.

**Software, same PWM period.** `core_step()` sets `pwm_enable = false`
when any phase current exceeds `i_trip`, or after 3 consecutive bad
encoder frames. The ISR then clears MOE.

**Software, next 1 ms tick.** `drive_step()` checks:

- bus over- and under-voltage (with hysteresis)
- over-temperature
- I²t (10 A rms continuous, 20 A peak for 1 s)
- gate-driver nFAULT
- following error
- loss of communication: consumer heartbeat 0x1016, or a SYNC timeout in
  CSP/CSV/CST

Any latched fault moves CiA 402 to FAULT REACTION ACTIVE and then FAULT,
with the bridge switched off. A fault can only be reset once its cause has
gone. Every change of the error code sends an EMCY message with the CiA
301/402 code.

| Fault | Code |
|---|---|
| HW over-current | 0x2311 |
| SW over-current | 0x2320 |
| I²t | 0x2350 |
| Over-voltage | 0x3210 |
| Under-voltage | 0x3220 |
| Over-temperature | 0x4310 |
| Gate driver | 0x5400 |
| Encoder | 0x7305 |
| Heartbeat / SYNC lost | 0x8130 |
| Following error | 0x8611 |
| Calibration | 0x6320 |

## 5. CANopen / CiA 402

The stack in `firmware/canopen/` was written for this project and is
hardware-independent. It provides:

- NMT and heartbeat (producer and consumer)
- SDO server with expedited and segmented transfers. Block transfer is not
  implemented; `tools/flash_can.py` uses segmented transfer.
- SYNC, and 4 RPDOs and 4 TPDOs with **dynamic mapping**. Mappings are
  validated against the OD's PDO-mappable flags.
- EMCY

Frames are classic 8-byte CANopen frames. The FDCAN controller runs at
1 Mbit/s nominal and 5 Mbit/s data. Bit-rate switching is enabled per
frame with 0x2040 sub2, so classic-only masters such as the EL6751 still
work.

Default PDO mapping. The spec puts the target torque in RxPDO2 and the
torque actual value in TxPDO2. Here they move to PDO1 so every PDO fits in
8 bytes:

| PDO | COB-ID | Content | Bytes |
|---|---|---|---|
| RxPDO1 | 0x200+id | 0x6040 controlword, 0x6060 mode, 0x6071 target torque | 5 |
| RxPDO2 | 0x300+id | 0x607A target position, 0x60FF target velocity | 8 |
| RxPDO3 | 0x400+id | 0x60B1 velocity offset, 0x60B2 torque offset | 6 |
| TxPDO1 | 0x180+id | 0x6041 statusword, 0x6061 mode display, 0x603F error code, 0x6077 torque | 7 |
| TxPDO2 | 0x280+id | 0x6064 position, 0x606C velocity | 8 |
| TxPDO3 | 0x380+id | (disabled) 0x60F4 following error, 0x1001 | 5 |
| TxPDO4 | 0x480+id | (disabled, event 100 ms) 0x2030 Vbus, Iq | 8 |

RPDOs default to transmission type 255, so they are applied on reception
and also work without SYNC. TPDOs default to type 1 (every SYNC). For
strict CSP latching, set 0x1400/0x1401 sub2 to 1.

**Operating modes.** The drive supports CSP (8), CSV (9), CST (10),
PP (1), PV (3), homing (6) and calibration (−1, manufacturer). Homing
methods 35/37 home on the current position; 17/18 use the
negative/positive limit switch with back-off.

**Units.**

| Quantity | Unit |
|---|---|
| Position | increments (16384 per revolution) |
| Velocity | increments/s |
| Torque | per-mille of rated current (0x6075, mA) |

The EDS file is generated by `tools/gen_eds.py`. `tests/tools/test_eds.py`
checks that it contains exactly the same entries as the C object
dictionary.

## 6. Bootloader and update

| Region | Address | Size |
|---|---|---|
| Bootloader | 0x0800 0000 | 28 KB |
| Boot-control records | 0x0800 7000 | 4 KB (2 pages) |
| Slot A (application) | 0x0800 8000 | 224 KB |
| Slot B (update) | 0x0804 0000 | 224 KB |
| Config / calibration | 0x0807 8000 | 32 KB (2 × 16 KB, wear-levelled) |
| CCM SRAM | 0x1000 0000 | 32 KB |

The image header is at offset 0x200. It holds the magic, version, size and
a CRC-32 that `tools/sign_image.py` patches in after linking. The update
procedure (`boot_logic.c` is unit-tested):

1. `0x1F51 = 0`: the application stores a magic word in `.noinit` RAM and
   resets into the bootloader.
2. `0x1F51 = 3`: the bootloader erases slot B.
3. `0x1F50`: the image streams into slot B as an SDO domain.
4. `0x1F51 = 1`: the bootloader verifies the CRC, marks the image
   `UPDATE_PENDING` and resets.
5. On the next boot, A and B are swapped and the state becomes `TESTING`.
   The application confirms itself once its self-test passes (gate driver
   configured). If it does not confirm within 3 boots, the bootloader
   swaps back.

Limitations, stated openly:

- The page-by-page swap is not power-fail atomic. An interrupted swap
  leaves one slot with a bad CRC, and the bootloader then boots or
  recovers from the other slot.
- ECDSA signature checking is not implemented.

## 7. Verification

| Level | What | Where |
|---|---|---|
| Unit (host) | 68 tests: maths, SVPWM, PI, current loop on an RL plant, PLL, trajectory, calibration, CiA 402, faults, I²t, config store with power-loss, CRC/image, SDO/PDO/NMT/HB/EMCY against the real OD, boot logic, SPI framing | `tests/unit`, run with `ctest` |
| Model-in-the-loop | 9 closed-loop tests: bandwidth, speed and load step, PP, CSP sine, full commissioning on an unknown motor, over-current and encoder faults | `tests/sim`, run with `pytest` |
| Tools | OD ↔ EDS consistency, image signing | `tests/tools` |
| Static analysis | cppcheck (blocking), MISRA C:2012 addon (report), clang-tidy, `-Wall -Wextra -Wconversion -Werror` | CI |
| HIL | step response, PP move, quick stop, heartbeat loss, fault injection (needs a rig) | `tests/hil` on a self-hosted runner |

### MISRA deviations (suppressed in `.cppcheck-suppressions`)

| Rule | Deviation |
|---|---|
| 15.5 | Early returns are used for guard clauses. |
| 8.7 | Public module APIs keep external linkage even when used by one translation unit. |
| 11.5 | `void *` is converted to an object pointer in the double buffer and the OD. |
| 18.4 | Pointer arithmetic is used in the config store. |

## 8. Not yet verified on hardware

The drivers in `firmware/drivers/` are written against the STM32G474
reference manual and checked against ST's CMSIS register definitions. They
have **not** been run on a board yet. Items to check during bring-up
(build plan weeks 1–2 and 5–7):

- the alternate-function and pin numbers in `bsp/board.h`;
- the ADC injected trigger selection (JEXTSEL = TIM1_TRGO2);
- the COMP input and DAC3 threshold routing;
- the OPAMP PGA gain and bias network;
- the DRV8353RS gate-current settings for the chosen FETs.
