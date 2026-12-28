# MATLAB and Simulink model of the RL-LMS equalizer

A QPSK link through an ISI channel with noise, an 11-tap complex LMS equalizer, and a Q-learning agent (6 states x 5 step sizes) that picks the step size for every symbol. It uses the same equations and settings as the STM32 firmware.

## Run it

1. In MATLAB, open this folder as the current folder.
2. Type `run_simulink_model`. It builds `rl_lms_equalizer.slx`, opens it, runs it, prints the wrong bits before and after, and plots the results.
3. No Simulink? `run_script_model` runs the same link as a plain MATLAB loop.

Only MATLAB and Simulink are needed, no extra toolboxes. To change the channel, edit the `channel` line in the run script: `moderate`, `severe` (both from the firmware) or `phase1` (`[0.90 0.45 0.25]`). To compare with ordinary LMS, set `p.muFixed` in `rl_lms_params.m` to a fixed step such as `0.003`.

## Files

| File | Purpose |
|---|---|
| `build_rl_lms_model.m` | Creates `rl_lms_equalizer.slx` |
| `lms_filter.m` | 11-tap LMS filter, used inside the model |
| `q_learning_agent.m` | Q-learning step-size agent, used inside the model |
| `rl_lms_params.m` | Channel, noise and training settings |
| `run_simulink_model.m`, `run_script_model.m` | Run with or without Simulink |
| `report_results.m` | Counts wrong bits and draws the plots |

## What has been checked

- `lms_filter.m` and `q_learning_agent.m` were run in GNU Octave against the firmware's own equalizer code compiled on a PC, with the same input. The outputs agreed to about 1e-6. On the severe channel every step choice matched for all 21,200 symbols. On the moderate channel they matched up to symbol 11,940, after which one choice differed because the firmware uses single precision. The wrong-bit counts were the same (0 and 25).
- `run_script_model.m` was run in Octave on all three channels, without the plots.
- `build_rl_lms_model.m` and `run_simulink_model.m` have **not** been run in MATLAB or Simulink. Only the block wiring was checked.

On the moderate channel the wrong bits after the equalizer change a lot with the random seed (1 to 179 in about 40,000 bits in our runs), and most come soon after training ends. The severe channel gave 0 in every run.

This model was written after the report and poster. It did not produce their figures, and it is not the original Phase 1 model.
