# Simulated performance (model-in-the-loop)

The firmware's control kernel and CiA 402 drive layer (C, built from `firmware/`) run
against the Python PMSM model in `tests/sim/pmsm_model.py` (Rs 0.15 ohm, Ls 80 uH, 7 pole pairs, J 5e-5 kg m^2, 24 V bus).
**These are simulation results, not hardware measurements.**
Regenerate with `python tests/sim/run_demo.py --out docs/sim`.

| Metric | Result | Target / truth |
|---|---|---|
| Current-loop bandwidth (1/(2 pi t63)) | 1687 Hz | >= 1500 Hz |
| Current step overshoot | 4.7% | - |
| Speed step 50 rad/s: overshoot | 3.9% | - |
| Speed step: 2 % settling time | 10 ms | - |
| 0.3 Nm load step: speed dip / final | 6.3 / 50.09 rad/s | recovers to 50 |
| PP move 2 rev: final error / overshoot | 0 / 2 inc | <= 20 inc |
| CSP 1 Hz +/-180 deg: max / rms error | 5 / 2.1 inc (0.11 deg max) | - |
| Identified Rs (true 0.25 ohm) | 0.2499 ohm | within 3 % |
| Identified Ls (true 120 uH) | 119.4 uH | within 15 % |
| Identified pole pairs / encoder dir | 11 / -1 | 11 / -1 |
| Encoder offset error | 0.18 deg | < 8 deg |
| Over-current reaction | bridge off in the same ISR (< 50 us) | < 1 PWM period |
| Encoder fault reaction | bridge off on 3rd bad frame (150 us) | - |
