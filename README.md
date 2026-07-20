# fuzzy-pid-autonomous-vehicle-control
Fuzzy-PID controller for 4WS autonomous vehicle path tracking — MSc thesis project
# Fuzzy-PID Intelligent Control for Autonomous Vehicle Lateral Dynamics

Design, simulation, and comparative evaluation of a **Fuzzy-PID controller** against a
classical **PID controller** for lateral (path-tracking) control of a four-wheel-steering
(4WS) autonomous vehicle. Developed as part of an MSc thesis in Electrical Engineering
(Intelligent Control Systems).

## Overview

Classical PID controllers struggle with the nonlinear, time-varying dynamics of vehicle
lateral control. This project implements a **Fuzzy Inference System (FIS)** that adapts PID
gains online based on lateral error and error rate, and compares it against a fixed-gain PID
baseline across two standard maneuvers — a Double Lane Change (DLC) and an ISO 3888-2 Moose
Test — at multiple speeds (20–100 km/h) and road conditions (dry / wet, μ = 0.6).

The controller tracks an explicitly derived ideal yaw-rate reference that accounts for the
understeer coefficient, instead of the simpler front-wheel-steering-based reference used in
prior published work (Wang & Zhang, 2010) that this project validates against.

## Tech Stack

`MATLAB` · `Simulink` · `Fuzzy Logic Toolbox` · `Fuzzy Inference System (FIS)` ·
`PID Control` · `State-Space Modeling` · `Control Systems`

## Key Results

**Moose Test (ISO 3888-2) — 100 km/h**

| Metric | PID | Fuzzy-PID |
|---|---|---|
| Settling time (s) | 20.00 | 8.22 |
| Peak error (m) | 2.0621 | 0.0419 |
| Steady-state error (m) | 1.8256 | 0.0000 |
| IAE (m·s) | 6.8702 | 0.1542 |

At 100 km/h the fixed-gain PID controller fails to settle within the test window and shows
growing oscillation, while the Fuzzy-PID controller remains stable throughout.

**Double Lane Change — 60 km/h, wet road (μ = 0.6)**

| Metric | PID | Fuzzy-PID |
|---|---|---|
| RMS error (m) | 0.2351 | 0.0192 |
| Max error (m) | 0.4749 | 0.0432 |
| Steer max (deg) | 23.1 | 17.6 |

Full results across 20/60/80/100 km/h, both maneuvers, and yaw-rate/side-slip comparisons
are in `/results`.

## Repository Structure

```
/fis                     Fuzzy inference system candidates (.fis)
/simulink                Simulink model — 4WS path tracking, PID vs Fuzzy-PID
/matlab                  FIS loading, reference-path generation, performance analysis
/results
  /dlc                   Double Lane Change plots (20/60/80 km/h, wet road)
  /moose                 Moose Test (ISO 3888-2) plots (20/60/100 km/h)
  /yaw_beta              Yaw rate & side-slip angle comparison plots (20/60/100 km/h)
  /step_response         Step response figures (.fig — open in MATLAB)
README.md
```

## Model Parameters

- Vehicle model: 2-DOF lateral dynamics, 4WS, mass 3018 kg (Wang & Zhang, 2010)
- FIS: 7×7 rule base, Mamdani inference
- Corrected input ranges (post-calibration): E ∈ [-1.2, 1.2], EC ∈ [-3.0, 3.0]

## How to Run

```matlab
% MATLAB R2015a+ / Simulink

% 1. Load a controller FIS (see /fis for the evaluated candidate)
fis = readfis('fis/Full_Robust_PID_5MF.fis');

% 2. Open and run the Simulink model — produces PID/Fuzzy-PID response
%    data (t_pid, y_pid, t_fuzzy, y_fuzzy, ...) in the MATLAB workspace
open('simulink/FUZZY_4WFS_WITHPathtrack60_PID.slx');

% 3. Generate comparison metrics and plots from the workspace results
matlab/draw_anakyze_moose_final.m
```

## Author

Sami Elaiwa — MSc Electrical Engineering, Intelligent Control Systems
