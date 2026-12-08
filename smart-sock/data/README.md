# Straight-walking log

[`straight-walk-2026-11-02.csv`](straight-walk-2026-11-02.csv) is the dashboard recording from one sock during a straight-walking trial on 2 November 2026: 86 rows over 42.6 seconds.

## Reading the columns

- **Sampling.** The dashboard polls the controller every 500 ms, so rows arrive about twice a second. That is enough to see load shift between heel and forefoot, but too coarse to time individual gait events.
- **Pressure.** `TotalPress_g`, `PeerPress_g` and `P1` to `P18` are labelled in grams by the firmware, but the insoles were never calibrated against known weights. Treat them as raw sensor counts.
- **Posture and ratios.** `Posture`, `FrontRatio` and `HeelRatio` come from the pressure insole and change from row to row as the foot rolls through each step.
- **Motion.** `Knee_degs` and `Turn_degs` are the gyroscope’s rotation rates about the knee axis and the vertical axis.
- **Timing fields.** This log predates the current rhythm correction. In the current firmware, `PhaseError` measures timing error relative to the expected half-cycle offset. `DistanceEst_cm` uses phase separation and the configured stride length as a proxy for distance.

## What the log shows

The two gyroscope columns hold the same values in every row: 5.74 °/s and −0.88 °/s. A leg that is walking cannot produce constant rotation rates, so the motion sensor’s readings stopped updating during the trial. Because the freezing detector treats a leg as motionless when combined rotation stays below 10 °/s for a second, it labelled every row `Freeze!`, and the two-sock freezing flag (`FOG`) is raised in 51 of the 86 rows.

The other five walking tasks logged that day show the same constant values. The pressure channels were working; the motion channel was not. Fixing that is the first step before any walking result from these trials can mean anything.

[Back to Smart Sock](../README.md)
