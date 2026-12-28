# RL-Based Step-Size Control for LMS Equalizer Convergence

## Project links

### 📁 [Google Drive folder](https://drive.google.com/drive/folders/1mqVCEZjuw7Hzn8t5-UcJJ3zuDznJ0tXO?usp=sharing)
### 💻 [Source code (zip)](https://github.com/trishiralva/digital-stethoscope-rl-lms/raw/main/DCS_Project_Source_Code.zip)
### 📈 [Live dashboard](https://digital-stethoscope-alpha.vercel.app/)

## About

Real-time on an STM32F407 digital stethoscope with ECG monitoring.
Project-Based Learning, Phase 2, EC353IA Principles of Digital Communication Systems, Department of ECE, RV College of Engineering.

**Team:** Adit Somvanshi, Trishir S Alva, Rushil Sachdeva. **Guide:** Dr. Jayanthi P N.

## What it does

The board samples heart sound (MAX9814, PA0) and ECG (AD8232, PA1) at 500 Hz, filters both, and works out a heart rate from each. The filtered heart sound is also sent over a simulated QPSK link with intersymbol interference. An 11-tap LMS equalizer recovers it, and a small Q-learning agent picks the LMS step size.

## Folders

| Folder | Contents |
|---|---|
| `firmware/stethoscope_rl_equalizer_f407vgt` | Current Arduino sketch (STM32duino). Start here. |
| `firmware/stethoscope_rl_equalizer_disc1` | Earlier sketch, kept for reference |
| `firmware/serial_tests` | Serial and USB CDC test sketches, and why COM5 stays blank |
| `dashboard` | Web dashboard (`index.html`) and how to run it |
| `simulation` | Python LMS simulations and their plots |
| `simulink` | MATLAB and Simulink model of the RL-LMS equalizer |
| `docs` | Report, presentation (27 slides, plus the 43-slide `Presentation_Detailed.pptx`), and posters in A4 and A3 (three-column, and RVCE format in `Poster_RVCE_Format_*`) |
| `assets` | Schematic image, hardware photos, diagrams, screenshots, poster and report sources |
| `media` | Demo video |
| `DCS_Project_Source_Code.zip` | The `firmware`, `dashboard`, `simulation` and `simulink` folders in one download |

## Quick start

1. Open the `f407vgt` sketch in Arduino IDE. Board settings are at the top of the file and in `dashboard/README.md`.
2. Upload over ST-LINK, then plug a second cable into the board's micro-USB port.
3. Open the dashboard in Chrome or Edge and click **Connect board**. Without a board, click **Play recorded demo**.

## Results

| Result | Value | Where it was measured |
|---|---|---|
| BER before and after the equalizer | 1.0×10⁻² → 3.0×10⁻⁶ | Live board, simulated channel |
| Heart rate, stethoscope / ECG | 95–100 / 96–99 BPM | Live board, one subject, no reference device |
| BER before and after the equalizer | 10,864 → 21 ppm | Firmware code run on a PC |
| BER at Eb/N0 = 20 dB, moderate ISI | 4.0×10⁻⁵ | Browser simulation |
| SNR with ECG-referenced LMS | 2.5 → 5.1 dB | Python simulation |

## Limits

The channel and its noise are generated in software, on the board as well as in the simulations. Live eye diagrams need the current sketch on the board. This is an educational prototype, not a medical device. Run the laptop on battery whenever ECG electrodes are on a person.
