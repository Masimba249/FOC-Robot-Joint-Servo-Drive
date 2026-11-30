# Hardware (rev A)

The KiCad project, schematic PDF and Gerbers will go in this folder during
weeks 5–7 of the build plan. Until then, the firmware runs on the
**NUCLEO-G474RE + X-NUCLEO-IHM08M1** (or B-G431B-ESC1) dev kit. The pin map
in `firmware/bsp/board.h` is the single place that changes between boards.

## Target specification

| Parameter | Target |
|---|---|
| Supply voltage | 12–48 V DC |
| Continuous phase current | 10 A rms (20 A peak for 1 s) |
| PWM | 20 kHz, centre-aligned |
| Encoder | AS5047P 14-bit absolute, SPI |
| Fieldbus | CAN-FD, 1 Mbit/s arbitration, 5 Mbit/s data |
| Board | ≤ 60 × 60 mm, 4 layers |

## Block diagram

```
          48 V ──┬── TVS + reverse-polarity FET ── bulk + ceramic DC link ──┐
                 │                                                          │
                 └── buck 48→12 V ──┬── DRV8353RS (gate drive, charge pump)  │
                                    └── buck/LDO 12→3.3 V ── MCU, encoder,  │
                                                             CAN PHY        │
  STM32G474RE ── TIM1 6×PWM ──► DRV8353RS ──► 6 × BSC014N06NS ──► motor U V W
      │  ▲                                     │ low-side shunts 3 × 2 mΩ
      │  └── OPAMP1-3 (PGA) ◄── Kelvin sense ──┘
      │  └── COMP1/2/4 + DAC3 ──► TIM1 BRK (HW over-current trip)
      ├── SPI1 ── AS5047P (diametric magnet on the motor shaft)
      ├── SPI3 ── DRV8353RS config / status
      ├── FDCAN1 ── TCAN1042 ── CAN bus (to PLC / USB-CAN)
      └── ADC ── Vbus divider, NTC on the power stage
```

## Design rules

- **Stack-up**:
  - L1: signals and power components
  - L2: solid GND
  - L3: power planes (VBUS, 12 V, 3.3 V)
  - L4: signals
- **Commutation loop**: keep the loop from the DC-link capacitors through
  the high-side FET, low-side FET and shunt as small as possible. Place
  the ceramics right next to each half-bridge.
- **Shunt sensing**: use Kelvin connections, routed as differential pairs
  to the op-amp inputs. Bias the signal to mid-rail; the scaling is in
  `board.h` (`AMPS_PER_COUNT`).
- **Grounding**: keep the power section physically separate from the
  MCU/analogue section, with a single star-point ground at the shunts.
- **Thermal**: thermal vias under the FETs to a bottom-side copper pour or
  heatsink pad. Put the NTC next to the low-side FETs.
- **Connectors**: a Tag-Connect TC2030 for SWD, and 2 GPIOs for limit
  switches (with pull-ups, switch to GND).

## Indicative BOM

See `bom.csv`. At prototype quantity 5, the assembled board costs about
$35–60 at JLCPCB/PCBWay. Add about $40–80 for a test motor, magnet and
encoder breakout, plus a 24 V bench supply.

## Bring-up order

Bring the board up one stage at a time:

1. Power rails, with no MCU fitted or held in reset.
2. MCU and SWD; LED blink from the bootloader.
3. CAN: the boot-up message appears on the bus.
4. Gate driver at low voltage (12 V, current-limited supply). Check its
   SPI read-back, then PWM on the scope with the motor disconnected.
5. Current-sense offsets and scaling with a known DC current.
6. Motor connected; run the calibration (`tools/commission.py calibrate`).
7. Full voltage, then the step-response and HIL tests.
