# Simulated performance (model-in-the-loop)

Firmware control kernel + CiA 402 drive layer (C) against a Python PMSM model
(Rs 0.15 ohm, Ls 80 uH, 7 pole pairs, J 5e-5 kg m^2). Not hardware measurements.

| Metric | Result | Target |
|---|---|---|
| Current-loop bandwidth (from t63) | 1687 Hz | >= 1500 Hz |
| Speed step 50 rad/s: overshoot | 3.9% | < 25 % |
| Speed before load step | 50.10 rad/s | 50 rad/s |
| PP move 2 rev: final error | 1 inc | <= 20 inc |
