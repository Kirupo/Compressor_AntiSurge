# Centrifugal compressor: anti-surge and throughput control

Industrial Automation course project (AASTU, Electromechanical Engineering, May 2026).
Team: Kirubel Girma, Mikiyas Elias, Hailegiorgis Tesfaye, Mohammed Yimer, Firaol Amid, Natnael Tedla.

A centrifugal compressor on a variable-speed drive has two loops that fight each other: the **anti-surge loop** opens
a recycle valve when the operating point approaches the surge line, and the **throughput loop** holds the delivered
mass flow. The project models both, tunes PID controllers with Ziegler–Nichols, and implements the logic on a
Siemens S7 PLC.

## Model (`Main_Analysis_and_PID_Tuning.m`)
| Block | Transfer function |
|---|---|
| Surge process (pressure ratio) | G_sur = 1.8 / ((2s+1)(0.5s+1)) |
| Throughput process (mass flow, integrating) | G_th = 2.2 / (s(3s+1)) |
| Recycle valve actuator | G_rv = 1 / (0.2s+1) |
| Flow and pressure transmitters | H = 1 / (0.05s+1) |
| Load disturbance | G_ld = 1.5 / (0.5s+1) |

- Surge loop (self-regulating): Ziegler–Nichols open-loop reaction-curve method (inflection tangent → K, L, T).
- Throughput loop (integrating): slope and apparent dead time from the final ramp of the step response.
- Closed-loop PID simulation of both loops with a load-shedding disturbance; gains saved in `ZN_Tuning_Results.mat`.

## Files
| File | What |
|---|---|
| `Main_Analysis_and_PID_Tuning.m` | Models, tuning, closed-loop plots |
| `Simulink_Model_Builder.m` → `Compressor_Control.slx` | Simulink model of both loops |
| `Compressor_AntiSurge.ap17` | TIA Portal V17 project (PLC logic + HMI) |
| `INDUSTRIAL_updated finalll.pdf` | Full report (40 pages) |

## Run
```matlab
Main_Analysis_and_PID_Tuning
Simulink_Model_Builder      % then open Compressor_Control.slx and run
```
