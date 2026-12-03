## Sines: amplitude ratio / delay (ms), average over the four legs

| Joint | Model | 0.5 Hz | 1 Hz | 2 Hz | 4 Hz |
|---|---|---|---|---|---|
| hip | simulation, body fixed | 0.98 / 41 | 1.00 / 35 | 1.06 / 34 | 1.19 / 43 |
| hip | real robot | 0.97 / 43 | 0.99 / 39 | 0.94 / 37 | 1.01 / 39 |
| hip | fitted model, body hanging | 0.98 / 42 | 0.99 / 38 | 0.98 / 39 | 0.99 / 40 |
| thigh | simulation, body fixed | 0.98 / 41 | 0.99 / 35 | 1.04 / 34 | 1.15 / 41 |
| thigh | real robot | 0.98 / 43 | 0.99 / 38 | 1.00 / 37 | 1.05 / 40 |
| thigh | fitted model, body hanging | 0.98 / 42 | 0.98 / 38 | 1.01 / 37 | 1.02 / 40 |
| calf | simulation, body fixed | 0.98 / 41 | 0.98 / 35 | 0.98 / 32 | 0.95 / 32 |
| calf | real robot | 0.94 / 67 | 0.96 / 51 | 0.99 / 44 | 1.01 / 43 |
| calf | fitted model, body hanging | 0.96 / 68 | 0.96 / 52 | 0.97 / 44 | 0.96 / 42 |

## Steps (average of +0.2 and -0.2 rad)

| Joint | Model | Rise time 10-90 % (ms) | Overshoot (%) | Final error (rad) | Torque RMS (N*m) |
|---|---|---|---|---|---|
| hip | simulation, body fixed | 48 | 18.2 | +0.000 | 1.36 |
| hip | real robot | 49 | 8.9 | +0.000 | 1.30 |
| hip | fitted model, body hanging | 50 | 7.1 | +0.000 | 1.27 |
| thigh | simulation, body fixed | 48 | 16.0 | -0.012 | 0.91 |
| thigh | real robot | 47 | 12.5 | -0.013 | 0.85 |
| thigh | fitted model, body hanging | 48 | 8.8 | -0.012 | 0.83 |
| calf | simulation, body fixed | 46 | 2.7 | +0.005 | 0.55 |
| calf | real robot | 50 | 1.5 | +0.003 | 0.61 |
| calf | fitted model, body hanging | 45 | 1.6 | +0.005 | 0.55 |

## Sim vs real angle RMS (rad): mean over a joint's tests, average over the four legs

| Joint | Body fixed | Body hanging | Fitted model | Explained by the hanging | Explained by the fit | Left |
|---|---|---|---|---|---|---|
| hip | 0.0080 | 0.0052 | 0.0038 | 35 % | 18 % | 47 % |
| thigh | 0.0049 | 0.0044 | 0.0029 | 10 % | 31 % | 59 % |
| calf | 0.0146 | 0.0147 | 0.0061 | 0 % | 59 % | 42 % |

## Fitted model: gap per run (rad); the fit used only the first FR run

| Run | hip | thigh | calf |
|---|---|---|---|
| real_FL_20261130_185111 | 0.0040 | 0.0029 | 0.0060 |
| real_FR_20261130_184554 | 0.0035 | 0.0029 | 0.0058 |
| real_FR_20261130_185637 | 0.0037 | 0.0030 | 0.0057 |
| real_RL_20261130_185451 | 0.0038 | 0.0029 | 0.0055 |
| real_RR_20261130_185252 | 0.0037 | 0.0028 | 0.0072 |
