# Minimum-time low-speed regression

`MechanicalMinimumTimeLowSpeed.mat` freezes the numeric prediction parameters
and shooting interval that exposed the FSG2026 planning failure on 2026-10-05.
The track used 0.1 m samples and a 0.2 m/s initial speed. The interval starts
at station 775.591213 m with a speed of approximately 0.1125 m/s.

The file contains the 51 shooting variables (`z`), endpoint curvature (`k`),
endpoint heading (`h`), and numeric predictor parameters (`p`). It requires no
failed-plan cache or simulation result files.

The regression perturbs initial body heave by 5e-8 m. With the former 38
substeps (approximately 0.0147 s each), the normalized defect sensitivity was
approximately 19,678. Low-speed substeps below 0.004 s keep this sensitivity
below 10 while retaining the same physical equations and actuator limits.
