# Stethoscope RL-LMS dashboard — how to run

## 1. Flash the board
1. Open `stethoscope_rl_equalizer_f407vgt.ino` in Arduino IDE.
2. Tools: Board = **Generic STM32F4 series**, Board part number = **Generic F407VGTx**,
   U(S)ART support = **Disabled (No Serial support)** (the generic default UART sits on PA0/PA1, the sensor pins),
   USB support = **CDC (generic 'Serial' supersede U(S)ART)**, Upload method = STM32CubeProgrammer (SWD).
   The sketch sets the clock from the board's 8 MHz crystal itself (the generic variant
   would use the internal RC oscillator, which is not accurate enough for USB).
3. Keep the ST-LINK mini-USB cable in (power + upload) and plug a micro-USB cable into the board's USB USER port.
4. Upload.

## 2. Serial Plotter (quick check)
Port = the "USB Serial Device" COM port (not COM5). Type a digit in the message box and press Send:
- `0` waveforms: original / before EQ / after EQ / ECG / BPMs (default)
- `1` QPSK symbol values before vs after EQ (ideal ±707)
- `2` bit error rate before vs after EQ, MSE, RL step size
- `R` retrain the equalizer from scratch, `H` switch the simulated channel

## 3. Dashboard
1. **Close Arduino Serial Monitor/Plotter** (only one program can open the COM port).
2. Open `index.html` in **Chrome or Edge** (double-click the file).
3. Click **Connect board** and pick the USB Serial Device port. The dashboard sends `3`
   so the firmware streams dashboard data. Click **Disconnect** to free the port.
4. Buttons: **Retrain equalizer** and **Switch channel**.
   Suggested demo: watch BER drop → press Switch channel (BER jumps, μ explores, the equalizer can
   lock to a wrong solution while MSE still looks fine) → press Retrain (known training symbols,
   BER returns to ~0).
5. No board? Click **Play recorded demo** (data recorded from the same firmware DSP code
   running on a PC with simulated heart/ECG/50 Hz signals).

If Connect does nothing when opened as a file, serve the folder locally:
`python -m http.server 8000` in this folder, then open http://localhost:8000/index.html

## What the numbers mean
- **Instantaneous BPM**: autocorrelation of the last 6 s of the beat envelope, 40-180 BPM. Clear beats are
  shown after about 5 s, weak ones after about 9 s. `≈` (stethoscope only) is a
  low-confidence rate from a weak repeating beat in the last 10 s and can be wrong. `--` means no repeating beat
  could be measured. The stethoscope rate never uses the ECG.
- **Save 20 s of data**: saves every line the board sends to a text file. With the current sketch it includes the raw ADC readings.
- **40 s average**: mean of the valid readings in the last 40 s. Time without a heartbeat is left out.
- **Turn equalizer off**: bypasses the equalizer, so the output, BER, eye diagram and constellation all come
  from the unequalized signal. Counting restarts at each switch. It keeps training in the background.
  Also sent to the board as `X` (off) and `N` (on), which needs the current sketch for the Serial Plotter.
- **BER (board or recording)**: the firmware knows every bit it sent, so it counts wrong bits before and after
  the equalizer. With no errors the page shows `< 3/N` (95 % confidence limit for N bits), not zero.
- **Eye diagrams**: 48 consecutive received symbols at a time, joined with a raised-cosine pulse (roll-off 0.5).
- **BER test**: PRBS-15 (x^15 + x^14 + 1), run in the browser with a copy of the firmware's channel and
  RL-LMS equalizer, Gaussian noise, and the equalizer training on the known sequence throughout.
  It stops at 500 errors on both sides or 400,000 bits per point.

Older firmware still gives correct heart rates on this page, but no eye diagrams or bit counts.

## Honest scope
The QPSK channel and its noise are simulated inside the firmware; the equalizer demonstrates
digital-link equalization of the stethoscope data, not acoustic equalization of the chest piece.
Educational prototype, not a medical device. Laptop on battery whenever ECG electrodes are on a person.
