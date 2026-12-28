// =========================================================================
// DIGITAL STETHOSCOPE (PCG + ECG) WITH RL-TUNED LMS  -  STM32F407VGT6 (Generic F407VGTx)
// Corrected version of arduino_stethoscope_rl_equalizer.ino
//
//  1. 500 Hz sampling from a hardware timer (TIM3), mic on PA0, ECG on PA1
//  2. 20-100 Hz Butterworth band-pass on the microphone (corrected coeffs)
//  3. RL-tuned LMS 50/100 Hz hum canceller on mic and ECG
//  4. SIMULATED DCS link: 8-bit PCM -> PN scrambler -> QPSK -> ISI channel
//     + noise -> 11-tap complex LMS equalizer with Q-learning step size.
//     The channel and noise are generated in software: this demonstrates
//     channel equalization of a digital link, it does NOT equalize the
//     acoustic chest piece. Link quality is reported as MSE (dB) and bit errors.
//  5. Heart rate (stethoscope, link output and ECG) from the autocorrelation of
//     the last 6 s of the beat envelope, 40-180 BPM. A reading is only given when
//     the signal is strong enough AND repeats regularly; otherwise the BPM is 0
//     (stethoscope or electrodes not in contact).
//  6. Output views (send '0'..'4' from Serial Monitor, or set DEFAULT_PLOT_MODE):
//     0 Serial Plotter waveforms: original / before EQ / after EQ / ECG / BPMs
//     1 Serial Plotter QPSK symbol values before vs after EQ
//     2 Serial Plotter bit error rate before vs after EQ, MSE, RL step size
//     3 Dashboard stream for stethoscope_dashboard.html (weights, Q-table, ...)
//     4 Serial Plotter ALL GRAPHS in one view (default): before EQ, after EQ,
//       stethoscope and ECG waveforms in separate lanes + both BPMs + MSE + mu
//  7. Commands: 'R' retrain equalizer from scratch, 'H' switch simulated channel,
//     'X' equalizer off (output decided straight from the channel), 'N' equalizer on
//
// BOARD SETTINGS (Tools menu)
//   Board ................ STM32 MCU based boards > Generic STM32F4 series
//   Board part number .... Generic F407VGTx
//   U(S)ART support ...... Disabled (No Serial support)
//                          (the generic variant puts its default UART4 on PA0/PA1,
//                           the sensor pins, so the UART is switched off)
//   USB support .......... CDC (generic 'Serial' supersede U(S)ART)
//   (Discovery > STM32F407G-DISC1 also works with the same code.)
//   Upload method ........ STM32CubeProgrammer (SWD)
//   Port ................. the "USB Serial Device" COM port (micro-USB), NOT COM5
// WIRING
//   MAX9814 OUT -> PA0, AD8232 OUTPUT -> PA1, both GND -> board GND, VDD -> 3V
//   (PA0 is also the blue USER button: do not press it while measuring)
// SAFETY: educational prototype only. Run the PC on battery (unplugged from
//   mains) whenever ECG electrodes are on a person.
// =========================================================================

#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#if !defined(ARDUINO_GENERIC_F407VGTX) && !defined(ARDUINO_DISCO_F407VG)
  #error "Wrong board: Tools > Board > Generic STM32F4 series, Board part number > Generic F407VGTx"
#endif


// =========================================================================
// USER CONFIGURATION
// =========================================================================
#define ADC_BITS             12
#define ADC_MIDPOINT         2048.0f  // 12-bit ADC (0..4095)
#define MAINS_FREQ_HZ        50.0f    // 50 Hz (India/EU) or 60 Hz (US)
#define EQUALIZER_TAPS       11
#define EQUALIZER_DELAY      5        // centre tap (N-1)/2
#define PREAMBLE_SYMBOLS     1200     // known QPSK training symbols at start-up
#define PLOT_DECIMATION      5        // 500 Hz / 5 = 100 lines per second
#define DEFAULT_PLOT_MODE    4        // 0 waveforms, 1 symbols, 2 BER/MSE, 3 dashboard, 4 all graphs
                                      // change at run time by sending '0'..'3' over serial

// =========================================================================
// TYPE DEFINITIONS (kept above every function: the Arduino IDE inserts
// automatic function prototypes before the first function, so any struct used
// in a function signature must already be declared at that point)
// =========================================================================
#define RL_STATES   6
#define RL_ACTIONS  5

typedef struct {
  float    w_c1, w_s1, w_c2, w_s2;
  float    Q[RL_STATES][RL_ACTIONS];
  float    mse_edges[RL_STATES - 1];
  float    smooth_mse, epsilon, curr_mu;
  uint8_t  state, action;
  uint32_t rng;
} RLNotchFilter;

typedef struct { float re, im; } Cplx;

typedef struct {
  Cplx     w[EQUALIZER_TAPS], x_buf[EQUALIZER_TAPS], ch_reg[4], d_buf[EQUALIZER_DELAY + 1];
  uint8_t  pn0_buf[EQUALIZER_DELAY + 1], pn1_buf[EQUALIZER_DELAY + 1];
  float    Q[RL_STATES][RL_ACTIONS];
  float    smooth_mse, epsilon, curr_mu, last_mse_db;
  uint8_t  state, action, rx_byte_shift, recovered_byte;
  uint8_t  noeq_shift, noeq_byte;          // decoded WITHOUT equalizer (for comparison)
  Cplx     last_rx, last_y;                 // last channel output / equalizer output
  uint32_t sym_count, rng, scrambler_lfsr;
} RLLmsChannelEqualizer;

// Heart-rate tracker: 6 s of beat envelope at 100 Hz, analysed by autocorrelation
#define RATE_N           600      // 6 s at 100 Hz
#define RATE_MIN_FILL    400      // first reading after 4 s of signal
#define RATE_LAG_MIN     33       // 180 BPM
#define RATE_LAG_MAX     150      // 40 BPM
#define RATE_LAGS        (2 * RATE_LAG_MAX + 2)   // the check at two periods needs the longer lags
#define RATE_BLOCK       150      // 1.5 s: always holds at least one beat
typedef struct {
  float    buf[RATE_N];
  uint16_t head, fill;
  float    s1, s2, d1, d2;        // envelope smoother, difference delay line
  float    floorLevel;            // smallest envelope peak accepted as a signal (ADC counts)
  float    candidate;             // last rate, waiting for confirmation
  uint8_t  misses, agree;
  bool     useSlope;              // ECG: use the slope, so the QRS stands out from the T wave
  int      bpm;                   // 0 = no valid signal
} RateTracker;

#if defined(ARDUINO_GENERIC_F407VGTX)
extern "C" void SystemClock_Config(void);    // C linkage, declared before any function
#endif

#if defined(ARDUINO_GENERIC_F407VGTX)
// ---------------------------------------------------------------------------
// CLOCK FIX FOR THE GENERIC VARIANT
// "Generic F407VGTx" runs from the internal 16 MHz RC oscillator (HSI, about
// +/-1 %). USB needs a 48 MHz clock accurate to +/-0.25 %, so USB CDC may not
// enumerate. The board has an 8 MHz crystal (HSE), so this overrides the
// variant's weak SystemClock_Config(): 8 MHz HSE -> 168 MHz core, 48 MHz USB,
// APB1 42 MHz, APB2 84 MHz (same as the DISC1 variant).
// ---------------------------------------------------------------------------
extern "C" void SystemClock_Config(void)
{
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {};
  RCC_OscInitTypeDef RCC_OscInitStruct = {};
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }
  RCC_ClkInitStruct.ClockType = (RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                                 RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2);
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
    Error_Handler();
  }
}
#endif

const uint32_t MIC_PIN = PA0;          // NOT A0 (A0 is PC2 on this board)
const uint32_t ECG_PIN = PA1;          // NOT A1 (A1 is PC4 on this board)
const float    FS_HZ   = 500.0f;

// =========================================================================
// 500 Hz SAMPLE CLOCK (hardware timer). The ISR only counts ticks; the ADC is
// read in loop() as soon as a tick is pending. Missed ticks are counted.
// =========================================================================
HardwareTimer *sampleTimer = nullptr;
volatile uint32_t tickCount = 0;
uint32_t processedTicks = 0;
uint32_t missedSamples = 0;

void onSampleTick() { tickCount++; }

// =========================================================================
// 20-100 Hz BUTTERWORTH BAND-PASS @ 500 Hz (order-1 prototype -> biquad)
// scipy.signal.butter(1, [20, 100], 'band', fs=500)
// (the old coefficients {0.067455, 0, -0.067455}/{1, -1.142981, 0.865089}
//  are a narrow 67-78 Hz resonator, not 20-100 Hz)
// =========================================================================
const float BP_B[3] = { 0.35473657f, 0.0f, -0.35473657f };
const float BP_A[3] = { 1.0f, -1.07354379f, 0.29052686f };
float bp_x[3] = {0, 0, 0}, bp_y[3] = {0, 0, 0};

float bandpassMic(float x) {
  bp_x[2] = bp_x[1]; bp_x[1] = bp_x[0]; bp_x[0] = x;
  bp_y[2] = bp_y[1]; bp_y[1] = bp_y[0];
  bp_y[0] = BP_B[0] * bp_x[0] + BP_B[1] * bp_x[1] + BP_B[2] * bp_x[2]
          - BP_A[1] * bp_y[1] - BP_A[2] * bp_y[2];
  return bp_y[0];
}

// =========================================================================
// RL HELPERS
// =========================================================================

static inline float fastRand01(uint32_t *s) {
  uint32_t x = *s;
  x ^= x << 13; x ^= x >> 17; x ^= x << 5;
  *s = x;
  return (float)(x & 0x00FFFFFFUL) / 16777216.0f;
}

// =========================================================================
// MODULE 1: RL-TUNED LMS 50/100 Hz HUM CANCELLER
// Two-weight sinusoid canceller per harmonic. Notch width grows with mu, so mu
// is capped at 0.02 to avoid cutting heart-sound energy near 50 Hz.
// =========================================================================
static const float NOTCH_MU_TABLE[RL_ACTIONS] = { 0.0005f, 0.001f, 0.003f, 0.008f, 0.020f };


RLNotchFilter micNotch, ecgNotch;

void rlNotchInit(RLNotchFilter *f, uint32_t seed, float mseScale) {
  f->w_c1 = f->w_s1 = f->w_c2 = f->w_s2 = 0.0f;
  for (int s = 0; s < RL_STATES; s++)
    for (int a = 0; a < RL_ACTIONS; a++) f->Q[s][a] = 0.0f;
  // state = log-spaced error-power bins, scaled to the 12-bit signal range
  const float base[RL_STATES - 1] = { 2.0f, 8.0f, 25.0f, 80.0f, 250.0f };
  for (int i = 0; i < RL_STATES - 1; i++) f->mse_edges[i] = base[i] * mseScale;
  f->smooth_mse = 100.0f * mseScale;
  f->epsilon = 0.15f;
  f->state = RL_STATES - 1;
  f->action = RL_ACTIONS - 1;
  f->curr_mu = NOTCH_MU_TABLE[f->action];
  f->rng = seed;
}

// d_in: signal with hum, c1/s1: cos/sin of mains phase. Returns cleaned signal.
float rlNotchStep(RLNotchFilter *f, float d_in, float c1, float s1) {
  float c2 = c1 * c1 - s1 * s1, s2 = 2.0f * s1 * c1;     // 2nd harmonic
  float y = f->w_c1 * c1 + f->w_s1 * s1 + f->w_c2 * c2 + f->w_s2 * s2;
  float e = d_in - y;
  f->smooth_mse = 0.96f * f->smooth_mse + 0.04f * (e * e);

  uint8_t ns = 0;
  while (ns < (RL_STATES - 1) && f->smooth_mse >= f->mse_edges[ns]) ns++;

  float reward = -log10f(f->smooth_mse + 1e-3f) - 2.0f * f->curr_mu;
  float max_q = f->Q[ns][0];
  for (int a = 1; a < RL_ACTIONS; a++) if (f->Q[ns][a] > max_q) max_q = f->Q[ns][a];
  f->Q[f->state][f->action] += 0.15f * (reward + 0.90f * max_q - f->Q[f->state][f->action]);

  uint8_t na = 0;
  if (fastRand01(&f->rng) < f->epsilon) {
    na = (uint8_t)(f->rng % RL_ACTIONS);
  } else {
    float best_q = f->Q[ns][0];
    for (int a = 1; a < RL_ACTIONS; a++) if (f->Q[ns][a] > best_q) { best_q = f->Q[ns][a]; na = (uint8_t)a; }
  }
  f->epsilon = fmaxf(0.01f, f->epsilon * 0.9995f);
  float mu = NOTCH_MU_TABLE[na];
  f->curr_mu = mu;

  f->w_c1 += mu * e * c1;        f->w_s1 += mu * e * s1;
  f->w_c2 += 0.5f * mu * e * c2; f->w_s2 += 0.5f * mu * e * s2;
  f->state = ns; f->action = na;
  return e;
}

// =========================================================================
// MODULE 2: SIMULATED DCS LINK + 11-TAP COMPLEX RL-LMS EQUALIZER
// =========================================================================
static const float EQ_MU_TABLE[RL_ACTIONS]     = { 0.001f, 0.003f, 0.008f, 0.020f, 0.050f };
static const float EQ_MSE_EDGES[RL_STATES - 1] = { 0.003162f, 0.010f, 0.031623f, 0.100f, 0.316228f };
// Two simulated multipath (ISI) channels. Send 'H' to switch while running and
// watch the RL step size jump up, the weights re-adapt and the BER recover.
static const float H_CHANNELS[2][4] = {
  { 0.2797f, 0.8791f, 0.3396f, -0.1798f },     // 0: moderate ISI
  { 0.4500f, 0.7000f, -0.4500f, 0.3200f }      // 1: severe ISI
};
uint8_t channelId = 0;



RLLmsChannelEqualizer qpskEq;

void rlEqInit(RLLmsChannelEqualizer *eq) {
  for (int i = 0; i < EQUALIZER_TAPS; i++) {
    eq->w[i].re = (i == EQUALIZER_DELAY) ? 1.0f : 0.0f; eq->w[i].im = 0.0f;
    eq->x_buf[i].re = eq->x_buf[i].im = 0.0f;
  }
  for (int i = 0; i < 4; i++) eq->ch_reg[i].re = eq->ch_reg[i].im = 0.0f;
  for (int i = 0; i <= EQUALIZER_DELAY; i++) {
    eq->d_buf[i].re = eq->d_buf[i].im = 0.0f;
    eq->pn0_buf[i] = eq->pn1_buf[i] = 0;
  }
  for (int s = 0; s < RL_STATES; s++)
    for (int a = 0; a < RL_ACTIONS; a++) eq->Q[s][a] = 0.0f;
  eq->smooth_mse = 1.0f; eq->epsilon = 0.20f;
  eq->state = RL_STATES - 1; eq->action = RL_ACTIONS - 1;
  eq->curr_mu = EQ_MU_TABLE[eq->action];
  eq->last_mse_db = 0.0f;
  eq->rx_byte_shift = 0; eq->recovered_byte = 128;
  eq->noeq_shift = 0; eq->noeq_byte = 128;
  eq->last_rx.re = eq->last_rx.im = eq->last_y.re = eq->last_y.im = 0.0f;
  eq->sym_count = 0; eq->rng = 0x9E3779B9UL; eq->scrambler_lfsr = 0xACE1U;
}

static inline uint8_t nextScramblerBit(RLLmsChannelEqualizer *eq) {
  uint32_t lfsr = eq->scrambler_lfsr;
  uint32_t bit  = ((lfsr >> 0) ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1U;
  eq->scrambler_lfsr = (lfsr >> 1) | (bit << 15);
  return (uint8_t)bit;
}

void rlEqProcessSymbol(RLLmsChannelEqualizer *eq, uint8_t raw_b0, uint8_t raw_b1, uint8_t pn0, uint8_t pn1) {
  const float INV_SQRT2 = 0.70710678f;
  uint8_t b0 = raw_b0 ^ pn0, b1 = raw_b1 ^ pn1;

  for (int i = EQUALIZER_DELAY; i > 0; i--) { eq->pn0_buf[i] = eq->pn0_buf[i - 1]; eq->pn1_buf[i] = eq->pn1_buf[i - 1]; }
  eq->pn0_buf[0] = pn0; eq->pn1_buf[0] = pn1;

  Cplx tx = { b0 ? -INV_SQRT2 : INV_SQRT2, b1 ? -INV_SQRT2 : INV_SQRT2 };   // QPSK map

  eq->ch_reg[3] = eq->ch_reg[2]; eq->ch_reg[2] = eq->ch_reg[1]; eq->ch_reg[1] = eq->ch_reg[0]; eq->ch_reg[0] = tx;
  Cplx rx = { 0.0f, 0.0f };
  const float *H_CHAN = H_CHANNELS[channelId];
  for (int k = 0; k < 4; k++) { rx.re += H_CHAN[k] * eq->ch_reg[k].re; rx.im += H_CHAN[k] * eq->ch_reg[k].im; }
  rx.re += (fastRand01(&eq->rng) + fastRand01(&eq->rng) + fastRand01(&eq->rng) - 1.5f) * 0.08f;   // channel noise
  rx.im += (fastRand01(&eq->rng) + fastRand01(&eq->rng) + fastRand01(&eq->rng) - 1.5f) * 0.08f;

  for (int i = EQUALIZER_TAPS - 1; i > 0; i--) eq->x_buf[i] = eq->x_buf[i - 1];
  eq->x_buf[0] = rx;

  Cplx y = { 0.0f, 0.0f };                                  // y = sum conj(w) * x
  for (int i = 0; i < EQUALIZER_TAPS; i++) {
    y.re += eq->w[i].re * eq->x_buf[i].re + eq->w[i].im * eq->x_buf[i].im;
    y.im += eq->w[i].re * eq->x_buf[i].im - eq->w[i].im * eq->x_buf[i].re;
  }

  for (int i = EQUALIZER_DELAY; i > 0; i--) eq->d_buf[i] = eq->d_buf[i - 1];
  eq->d_buf[0] = tx;

  Cplx d;
  if (eq->sym_count < PREAMBLE_SYMBOLS) {
    d = eq->d_buf[EQUALIZER_DELAY];                         // training mode
  } else {
    d.re = (y.re >= 0.0f) ? INV_SQRT2 : -INV_SQRT2;         // decision-directed mode
    d.im = (y.im >= 0.0f) ? INV_SQRT2 : -INV_SQRT2;
  }

  Cplx e = { d.re - y.re, d.im - y.im };
  eq->smooth_mse = 0.95f * eq->smooth_mse + 0.05f * (e.re * e.re + e.im * e.im);

  uint8_t ns = 0;
  while (ns < (RL_STATES - 1) && eq->smooth_mse >= EQ_MSE_EDGES[ns]) ns++;
  float mse_db = 10.0f * log10f(eq->smooth_mse + 1e-6f);
  eq->last_mse_db = mse_db;
  float reward = -mse_db - 2.0f * eq->curr_mu;

  float max_q = eq->Q[ns][0];
  for (int a = 1; a < RL_ACTIONS; a++) if (eq->Q[ns][a] > max_q) max_q = eq->Q[ns][a];
  eq->Q[eq->state][eq->action] += 0.15f * (reward + 0.90f * max_q - eq->Q[eq->state][eq->action]);

  uint8_t na = 0;
  if (fastRand01(&eq->rng) < eq->epsilon) {
    na = (uint8_t)(eq->rng % RL_ACTIONS);
  } else {
    float best_q = eq->Q[ns][0];
    for (int a = 1; a < RL_ACTIONS; a++) if (eq->Q[ns][a] > best_q) { best_q = eq->Q[ns][a]; na = (uint8_t)a; }
  }
  eq->epsilon = fmaxf(0.01f, eq->epsilon * 0.9995f);
  float mu = EQ_MU_TABLE[na];
  eq->curr_mu = mu;

  for (int i = 0; i < EQUALIZER_TAPS; i++) {                // complex LMS: w += mu * x * conj(e)
    eq->w[i].re += mu * (e.re * eq->x_buf[i].re + e.im * eq->x_buf[i].im);
    eq->w[i].im += mu * (e.re * eq->x_buf[i].im - e.im * eq->x_buf[i].re);
  }

  uint8_t rec_b0 = ((y.re < 0.0f) ? 1U : 0U) ^ eq->pn0_buf[EQUALIZER_DELAY];
  uint8_t rec_b1 = ((y.im < 0.0f) ? 1U : 0U) ^ eq->pn1_buf[EQUALIZER_DELAY];
  eq->rx_byte_shift = (uint8_t)((eq->rx_byte_shift << 2) | (rec_b0 << 1) | rec_b1);
  if (eq->sym_count >= PREAMBLE_SYMBOLS + EQUALIZER_DELAY &&
      ((eq->sym_count - PREAMBLE_SYMBOLS) % 4U) == 0U) {
    eq->recovered_byte = eq->rx_byte_shift;
  }
  // BEFORE equalization: slice the raw channel output. The strongest channel tap
  // is h[1], so rx carries the symbol sent 1 step earlier (delay 1, not 5).
  uint8_t nb0 = ((rx.re < 0.0f) ? 1U : 0U) ^ eq->pn0_buf[1];
  uint8_t nb1 = ((rx.im < 0.0f) ? 1U : 0U) ^ eq->pn1_buf[1];
  eq->noeq_shift = (uint8_t)((eq->noeq_shift << 2) | (nb0 << 1) | nb1);
  if (eq->sym_count >= PREAMBLE_SYMBOLS + 1 && ((eq->sym_count - PREAMBLE_SYMBOLS) % 4U) == 0U) {
    eq->noeq_byte = eq->noeq_shift;
  }
  eq->last_rx = rx; eq->last_y = y;

  eq->state = ns; eq->action = na;
  eq->sym_count++;
}

// =========================================================================
// HEART RATE AND FILTER STATE
// =========================================================================
float micDC = ADC_MIDPOINT;
RateTracker micTrack, eqTrack, ecgTrack;
int micBPM = 0, eqBPM = 0, ecgBPM = 0;

float ecgDC = ADC_MIDPOINT, ecgLP = 0.0f;

// mains reference oscillator (rotating phasor, no growing phase variable)
float mainsC = 1.0f, mainsS = 0.0f;
float mainsStepC, mainsStepS;

// link statistics
const float PCM_SCALE = 1000.0f;                  // +/-1000 ADC counts -> full PCM range
uint8_t sentHistory[3] = {128, 128, 128};
uint32_t linkBitErrors = 0, linkBitsChecked = 0, noEqBitErrors = 0;
bool retrainRequest = false;
bool equalizerOn = true;                          // 'X' = off (bypass), 'N' = on
void resetLinkStats() { linkBitErrors = linkBitsChecked = noEqBitErrors = 0; }

// plot accumulators (peak-preserving decimation)
uint8_t plotCount = 0;
uint8_t plotMode = DEFAULT_PLOT_MODE;
uint32_t dashLines = 0;

static inline float keepLarger(float acc, float v) { return (fabsf(v) > fabsf(acc)) ? v : acc; }

// =========================================================================
// HEART RATE BY AUTOCORRELATION
// Counting threshold crossings gives half the true rate when every second beat is
// missed and random numbers when there is only noise. Here the envelope is compared
// with a delayed copy of itself: the delay that matches best is the beat period, and
// how well it matches says whether there is a heartbeat at all.
// The work is spread over many samples (a few delays per 2 ms tick).
// =========================================================================
#define RATE_WEAK_CORR   0.36f    // smallest match accepted, if it stays the same for about 5 s
#define RATE_MIN_CORR    0.55f    // clear beat: match at one beat period ...
#define RATE_MIN_CORR2   0.30f    // ... and at two beat periods, shown after about 1 s
static float   rateX[RATE_N];     // snapshot being analysed (oldest first)
static float   rateR[RATE_LAGS];
static float   rateContrast = 0.0f;  // beat height above the average level
static int     rateLen = 0, rateLag = 0;
static uint8_t rateWho = 0;
RateTracker * const rateList[3] = { &micTrack, &eqTrack, &ecgTrack };

void rateInit(RateTracker *t, float floorLevel, bool useSlope) {
  memset(t, 0, sizeof(RateTracker));
  t->floorLevel = floorLevel; t->useSlope = useSlope;
}

// one new value, 100 times per second
void ratePush(RateTracker *t, float v) {
  float a = t->useSlope ? fabsf(v - t->d2) : fabsf(v);
  t->d2 = t->d1; t->d1 = v;
  t->s1 += 0.25f * (a - t->s1);
  t->s2 += 0.25f * (t->s1 - t->s2);
  t->buf[t->head] = t->s2;
  t->head = (uint16_t)((t->head + 1) % RATE_N);
  if (t->fill < RATE_N) t->fill++;
}

void rateLost(RateTracker *t) { t->bpm = 0; t->candidate = 0.0f; t->misses = 0; t->agree = 0; }

// keeps the last reading for about 3 s while the signal is unclear
void rateMiss(RateTracker *t) { if (++t->misses > 5) t->bpm = 0; if (t->agree > 0) t->agree--; }

// Copies the envelope and checks the level. Returns false if there is no signal.
bool rateBegin(RateTracker *t) {
  int n = t->fill;
  if (n < RATE_MIN_FILL) { rateLost(t); return false; }
  int idx = (t->head + RATE_N - n) % RATE_N;
  for (int i = 0; i < n; i++) { rateX[i] = t->buf[idx]; if (++idx == RATE_N) idx = 0; }
  float pk[RATE_N / RATE_BLOCK]; int blocks = n / RATE_BLOCK;
  for (int b = 0; b < blocks; b++) {              // block 0 = the most recent 1.5 s
    pk[b] = 0.0f;
    for (int i = 0; i < RATE_BLOCK; i++) pk[b] = fmaxf(pk[b], rateX[n - 1 - b * RATE_BLOCK - i]);
  }
  float recent = pk[0];
  for (int i = 1; i < blocks; i++) {              // sort, then take the (lower) median
    float k = pk[i]; int j = i - 1;
    while (j >= 0 && pk[j] > k) { pk[j + 1] = pk[j]; j--; }
    pk[j + 1] = k;
  }
  float ref = pk[(blocks - 1) / 2];
  if (recent < t->floorLevel || recent < 0.3f * ref) {   // contact lost: forget the old beats
    t->fill = RATE_BLOCK; rateLost(t); return false;
  }
  float base = 0.0f, mean = 0.0f, clip = 1.5f * ref, knock = 2.5f * ref; int cnt = 0;
  for (int i = 0; i < n; i++) if (rateX[i] <= knock) { base += fminf(rateX[i], clip); cnt++; }
  base /= (cnt > 0 ? cnt : 1);
  rateContrast = (ref - base) / (base + 1e-9f);
  if (rateContrast < 0.3f) { rateMiss(t); return false; }              // steady hum or noise, no beats
  int lastKnock = -1000;                                 // cut out knocks, from 80 ms before to 110 ms after
  for (int i = 0; i < n; i++) {
    if (rateX[i] > knock) { lastKnock = i; for (int k = (i > 8 ? i - 8 : 0); k < i; k++) if (rateX[k] <= knock) rateX[k] = 0.0f; }
    else if (i - lastKnock < 12) rateX[i] = 0.0f;
  }
  for (int i = 0; i < n; i++) { if (rateX[i] > knock) rateX[i] = 0.0f; rateX[i] = fmaxf(0.0f, fminf(rateX[i], clip) - base); mean += rateX[i]; }
  mean /= n;
  for (int i = 0; i < n; i++) rateX[i] -= mean;
  rateLen = n;
  return true;
}

float rateCorr(int lag) {
  float xy = 0.0f, xx = 0.0f, yy = 0.0f;
  for (int i = 0; i + lag < rateLen; i++) {
    float a = rateX[i], b = rateX[i + lag];
    xy += a * b; xx += a * a; yy += b * b;
  }
  return xy / sqrtf(xx * yy + 1e-9f);
}

void rateFinish(RateTracker *t) {
  float best = 0.0f; int lag = 0;
  for (int L = RATE_LAG_MIN; L <= RATE_LAG_MAX; L++)
    if (rateR[L] >= rateR[L - 1] && rateR[L] > rateR[L + 1] && rateR[L] > best) best = rateR[L];
  for (int L = RATE_LAG_MIN; L <= RATE_LAG_MAX && best > 0.0f; L++)   // shortest period that matches as well
    if (rateR[L] >= rateR[L - 1] && rateR[L] > rateR[L + 1] && rateR[L] >= 0.62f * best) { lag = L; break; }
  if (lag == 0 || rateR[lag] < RATE_WEAK_CORR || rateContrast < 0.4f) { rateMiss(t); return; }
  float twice = 0.0f;
  for (int L = 2 * lag - 6; L <= 2 * lag + 6 && L < RATE_LAGS; L++) twice = fmaxf(twice, rateR[L]);
  bool strong = rateR[lag] >= RATE_MIN_CORR && twice >= RATE_MIN_CORR2;
  float a = rateR[lag - 1], b = rateR[lag], c = rateR[lag + 1], den = a - 2.0f * b + c;
  float period = lag + (den < 0.0f ? 0.5f * (a - c) / den : 0.0f);
  float bpm = 6000.0f / period;                   // 100 envelope values per second
  bool same = t->candidate > 0.0f && fabsf(bpm - t->candidate) < 0.06f * bpm;
  t->agree = same ? (uint8_t)(t->agree + (strong ? 5 : 1)) : 0;
  t->candidate = bpm;
  if (t->agree >= 10) { t->agree = 10; t->bpm = (int)(bpm + 0.5f); t->misses = 0; }
  else if (++t->misses > 5) t->bpm = 0;
}

// called every sample: a few delays at a time, one tracker after the other
void rateWork() {
  RateTracker *t = rateList[rateWho];
  if (rateLag == 0) {
    if (!rateBegin(t)) { rateWho = (uint8_t)((rateWho + 1) % 3); return; }
    rateLag = RATE_LAG_MIN - 1;
  }
  for (int k = 0; k < 3 && rateLag < RATE_LAGS; k++, rateLag++) rateR[rateLag] = rateCorr(rateLag);
  if (rateLag >= RATE_LAGS) { rateFinish(t); rateLag = 0; rateWho = (uint8_t)((rateWho + 1) % 3); }
}

// =========================================================================
// DASHBOARD STREAM (plotMode 3), CSV lines read by stethoscope_dashboard.html
//  D,t_ms,mic,beforeEQ,afterEQ,ecg,micBPM,eqBPM,ecgBPM,mse_dB,mu,epsilon,state,
//    action,ber0_ppm,ber_ppm,missed,rx_re,rx_im,y_re,y_im,humMic,humEcg,notchMuMic,notchMuEcg,
//    channelId,training
//  W,w0re,w0im,...,w10re,w10im        equalizer weights (every 250 ms)
//  Q,q00,...,q54                      Q-table 6 states x 5 actions (every 500 ms)
//  B,bits,errorsBefore,errorsAfter    bit errors counted since the last reset (every 250 ms)
//  L,micLevel,ecgLevel               average ADC input, shows an ECG input stuck at 0 or 4095
//  A,mic0,ecg0,...,mic4,ecg4          raw 12-bit ADC readings (every line, for saved recordings)
//  E,rx0,y0,rx1,y1,...                48 consecutive symbols, in-phase x1000, before and after
//                                     the equalizer, for the eye diagrams (every 200 ms)
// =========================================================================
#define EYE_SYMBOLS 48
int16_t eyeRx[EYE_SYMBOLS], eyeY[EYE_SYMBOLS];
uint8_t eyeCount = 0;
int16_t rawMicBuf[PLOT_DECIMATION], rawEcgBuf[PLOT_DECIMATION];
float plotMic = 0.0f, plotLink = 0.0f, plotEcg = 0.0f, plotNoEq = 0.0f;
void sendDashboardFrame(uint32_t nowMs, float ber0_ppm, float ber_ppm);

// =========================================================================
// ONE SAMPLE OF PROCESSING (called at 500 Hz)
// =========================================================================
void processSample(uint32_t nowMs) {
  float rawMic = (float)analogRead(MIC_PIN);
  float rawEcg = (float)analogRead(ECG_PIN);

  rawMicBuf[plotCount] = (int16_t)rawMic; rawEcgBuf[plotCount] = (int16_t)rawEcg;

  // mains phasor update (renormalised so the amplitude cannot drift)
  float nc = mainsC * mainsStepC - mainsS * mainsStepS;
  float ns = mainsS * mainsStepC + mainsC * mainsStepS;
  float g  = 1.5f - 0.5f * (nc * nc + ns * ns);
  mainsC = nc * g; mainsS = ns * g;

  // ---- microphone: DC removal -> band-pass -> RL hum canceller ----
  micDC = 0.998f * micDC + 0.002f * rawMic;
  float micBP = bandpassMic(rawMic - micDC);
  float micClean = rlNotchStep(&micNotch, micBP, mainsC, mainsS);

  // ---- simulated DCS link: PCM -> QPSK -> ISI channel -> RL-LMS equalizer ----
  float normVal = micClean / PCM_SCALE;
  if (normVal > 1.0f) normVal = 1.0f;
  if (normVal < -1.0f) normVal = -1.0f;
  uint8_t qSample = (uint8_t)((normVal + 1.0f) * 127.5f + 0.5f);
  for (int sym = 0; sym < 4; sym++) {
    uint8_t raw_b0 = (qSample >> (7 - 2 * sym)) & 1U;
    uint8_t raw_b1 = (qSample >> (6 - 2 * sym)) & 1U;
    uint8_t pn0 = nextScramblerBit(&qpskEq);
    uint8_t pn1 = nextScramblerBit(&qpskEq);
    rlEqProcessSymbol(&qpskEq, raw_b0, raw_b1, pn0, pn1);
    if (eyeCount < EYE_SYMBOLS) {
      eyeRx[eyeCount] = (int16_t)(constrain(qpskEq.last_rx.re, -9.0f, 9.0f) * 1000.0f);
      eyeY[eyeCount]  = (int16_t)(constrain(equalizerOn ? qpskEq.last_y.re : qpskEq.last_rx.re, -9.0f, 9.0f) * 1000.0f);
      eyeCount++;
    }
  }
  // recovered_byte = sample sent 2 calls ago (equalizer delay 5 symbols)
  // noeq_byte      = sample sent 1 call ago  (channel delay 1 symbol)
  if (qpskEq.sym_count >= PREAMBLE_SYMBOLS + 16) {
    uint32_t before = __builtin_popcount((uint8_t)(qpskEq.noeq_byte ^ sentHistory[0]));
    noEqBitErrors += before;
    linkBitErrors += equalizerOn ? __builtin_popcount((uint8_t)(qpskEq.recovered_byte ^ sentHistory[1])) : before;
    linkBitsChecked += 8;
  }
  sentHistory[1] = sentHistory[0]; sentHistory[0] = qSample;
  uint8_t outByte = equalizerOn ? qpskEq.recovered_byte : qpskEq.noeq_byte;
  float linkOut = (((float)outByte / 127.5f) - 1.0f) * PCM_SCALE;
  float noEqOut = (((float)qpskEq.noeq_byte / 127.5f) - 1.0f) * PCM_SCALE;

  // ---- ECG: DC removal -> RL hum canceller -> low-pass -> R-peak BPM ----
  ecgDC = 0.996f * ecgDC + 0.004f * rawEcg;
  float ecgClean = rlNotchStep(&ecgNotch, rawEcg - ecgDC, mainsC, mainsS);
  ecgLP = 0.82f * ecgLP + 0.18f * ecgClean;

  // ---- plot output: 100 lines/s, keeps the largest value of each 5 samples ----
  plotMic  = keepLarger(plotMic, micClean);
  plotLink = keepLarger(plotLink, linkOut);
  plotNoEq = keepLarger(plotNoEq, noEqOut);
  plotEcg  = keepLarger(plotEcg, ecgLP);
  if (++plotCount >= PLOT_DECIMATION) {
    ratePush(&micTrack, plotMic); ratePush(&eqTrack, plotLink); ratePush(&ecgTrack, plotEcg);
    float ber_ppm  = (linkBitsChecked > 0) ? (1e6f * linkBitErrors / linkBitsChecked) : 0.0f;
    float ber0_ppm = (linkBitsChecked > 0) ? (1e6f * noEqBitErrors / linkBitsChecked) : 0.0f;
    if (plotMode == 0) {
      // Serial Plotter, waveform view: original vs before EQ vs after EQ
      Serial.print("Stethoscope_Wave:");   Serial.print(plotMic, 1);
      Serial.print(",Before_EQ_Wave:");    Serial.print(plotNoEq, 1);
      Serial.print(",After_EQ_Wave:");     Serial.print(plotLink, 1);
      Serial.print(",ECG_R_Peaks:");       Serial.print(plotEcg, 1);
      Serial.print(",Stethoscope_BPM:");   Serial.print(micBPM);
      Serial.print(",Equalized_BPM:");     Serial.print(eqBPM);
      Serial.print(",ECG_BPM:");           Serial.println(ecgBPM);
    } else if (plotMode == 1) {
      // Serial Plotter, symbol view: in-phase value of one QPSK symbol x1000 (ideal +/-707)
      Serial.print("Before_EQ_I_x1000:");  Serial.print(qpskEq.last_rx.re * 1000.0f, 0);
      Serial.print(",After_EQ_I_x1000:");  Serial.print(qpskEq.last_y.re * 1000.0f, 0);
      Serial.print(",Ideal_pos:707,Ideal_neg:-707");
      Serial.print(",RL_Eq_Mu_x1000:");    Serial.println(qpskEq.curr_mu * 1000.0f, 1);
    } else if (plotMode == 2) {
      // Serial Plotter, link quality view
      Serial.print("Before_EQ_BER_ppm:");  Serial.print(ber0_ppm, 0);
      Serial.print(",After_EQ_BER_ppm:");  Serial.print(ber_ppm, 0);
      Serial.print(",Link_MSE_dB:");       Serial.print(qpskEq.last_mse_db, 1);
      Serial.print(",RL_Eq_Mu_x1000:");    Serial.print(qpskEq.curr_mu * 1000.0f, 1);
      Serial.print(",Missed:");            Serial.println(missedSamples);
    } else if (plotMode == 4) {
      // Serial Plotter, ALL GRAPHS (8 traces = Arduino IDE 2 plotter maximum).
      // Waveforms sit in their own lanes (offset added, name shows the offset);
      // BPM, MSE and mu use their real values near the bottom.
      Serial.print("BeforeEQ_wave+2400:"); Serial.print(plotNoEq * 0.6f + 2400.0f, 0);
      Serial.print(",AfterEQ_wave+1500:"); Serial.print(plotLink * 0.6f + 1500.0f, 0);
      Serial.print(",Stethoscope+600:");   Serial.print(plotMic * 0.6f + 600.0f, 0);
      Serial.print(",ECG-600:");           Serial.print(plotEcg * 0.6f - 600.0f, 0);
      Serial.print(",Steth_BPM:");         Serial.print(micBPM);
      Serial.print(",ECG_BPM:");           Serial.print(ecgBPM);
      Serial.print(",EQ_MSE_dB:");         Serial.print(qpskEq.last_mse_db, 1);
      Serial.print(",RL_mu_x1000:");       Serial.println(qpskEq.curr_mu * 1000.0f, 1);
    } else {
      sendDashboardFrame(nowMs, ber0_ppm, ber_ppm);
    }
    plotMic = plotLink = plotEcg = plotNoEq = 0.0f;
    plotCount = 0;
  }

  // ---- heart rate, 0 = no valid signal ----
  rateWork();
  micBPM = micTrack.bpm; eqBPM = eqTrack.bpm; ecgBPM = ecgTrack.bpm;
}


// Serial.print(float, digits) is used instead of snprintf("%f"): the default
// Newlib Nano C library has float formatting in printf switched off.
static inline void pf(float v, int digits) { Serial.print(','); Serial.print(v, digits); }
static inline void pi(long v) { Serial.print(','); Serial.print(v); }

void sendDashboardFrame(uint32_t nowMs, float ber0_ppm, float ber_ppm) {
  float humMic = sqrtf(micNotch.w_c1 * micNotch.w_c1 + micNotch.w_s1 * micNotch.w_s1);
  float humEcg = sqrtf(ecgNotch.w_c1 * ecgNotch.w_c1 + ecgNotch.w_s1 * ecgNotch.w_s1);
  Serial.print('D'); pi((long)nowMs);
  pf(plotMic, 1); pf(plotNoEq, 1); pf(plotLink, 1); pf(plotEcg, 1);
  pi(micBPM); pi(eqBPM); pi(ecgBPM);
  pf(qpskEq.last_mse_db, 2); pf(qpskEq.curr_mu, 4); pf(qpskEq.epsilon, 4);
  pi(qpskEq.state); pi(qpskEq.action);
  pf(ber0_ppm, 0); pf(ber_ppm, 0); pi((long)missedSamples);
  pf(qpskEq.last_rx.re, 3); pf(qpskEq.last_rx.im, 3); pf(equalizerOn ? qpskEq.last_y.re : qpskEq.last_rx.re, 3); pf(equalizerOn ? qpskEq.last_y.im : qpskEq.last_rx.im, 3);
  pf(humMic, 1); pf(humEcg, 1); pf(micNotch.curr_mu, 4); pf(ecgNotch.curr_mu, 4);
  pi(channelId); pi(qpskEq.sym_count < PREAMBLE_SYMBOLS ? 1 : 0);
  Serial.println();
  Serial.print('A');                               // untouched ADC readings, all 500 per second
  for (int i = 0; i < PLOT_DECIMATION; i++) { pi(rawMicBuf[i]); pi(rawEcgBuf[i]); }
  Serial.println();
  dashLines++;
  if (dashLines % 25 == 0) {                       // equalizer weights, 4 times per second
    Serial.print('W');
    for (int i = 0; i < EQUALIZER_TAPS; i++) { pf(qpskEq.w[i].re, 4); pf(qpskEq.w[i].im, 4); }
    Serial.println();
  }
  if (dashLines % 50 == 0) {                       // Q-table, twice per second
    Serial.print('Q');
    for (int st = 0; st < RL_STATES; st++)
      for (int a = 0; a < RL_ACTIONS; a++) pf(qpskEq.Q[st][a], 2);
    Serial.println();
  }
  if (dashLines % 25 == 0) {                       // raw error counts, 4 times per second
    Serial.print('L'); pf(micDC, 0); pf(ecgDC, 0); Serial.println();   // average input levels, 0-4095
    Serial.print('B'); pi((long)linkBitsChecked); pi((long)noEqBitErrors); pi((long)linkBitErrors);
    Serial.println();
  }
  if (dashLines % 20 == 0 && eyeCount == EYE_SYMBOLS) {   // consecutive symbols, 5 times per second
    Serial.print('E');
    for (int i = 0; i < EYE_SYMBOLS; i++) { pi(eyeRx[i]); pi(eyeY[i]); }
    Serial.println();
    eyeCount = 0;
  }
}

// =========================================================================
void setup() {
  rateInit(&micTrack, 2.5f, false);        // smallest signal accepted, in ADC counts
  rateInit(&eqTrack, 2.5f, false);
  rateInit(&ecgTrack, 2.5f, true);
  Serial.begin(115200);                    // USB CDC: baud value ignored
  analogReadResolution(ADC_BITS);

  rlNotchInit(&micNotch, 0x13572468UL, 16.0f);   // 16 = (4096/1024)^2, 12-bit scaling
  rlNotchInit(&ecgNotch, 0x24681357UL, 16.0f);
  rlEqInit(&qpskEq);

  const float w = 2.0f * (float)M_PI * MAINS_FREQ_HZ / FS_HZ;
  mainsStepC = cosf(w); mainsStepS = sinf(w);

  // QPSK training preamble (known symbols, no scrambling)
  uint32_t pre_rng = 0xCAFEBABEUL;
  for (int i = 0; i < PREAMBLE_SYMBOLS; i++) {
    uint8_t pb0 = (fastRand01(&pre_rng) > 0.5f) ? 1 : 0;
    uint8_t pb1 = (fastRand01(&pre_rng) > 0.5f) ? 1 : 0;
    rlEqProcessSymbol(&qpskEq, pb0, pb1, 0, 0);
  }

  sampleTimer = new HardwareTimer(TIM3);
  sampleTimer->setOverflow((uint32_t)FS_HZ, HERTZ_FORMAT);
  sampleTimer->attachInterrupt(onSampleTick);
  sampleTimer->resume();
}

void loop() {
  // Serial commands: '0'..'4' output view, 'R' retrain equalizer from scratch
  // (weights + Q-table cleared, 1200 training symbols), 'H' switch ISI channel
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c >= '0' && c <= '4') plotMode = (uint8_t)(c - '0');
    else if (c == 'R' || c == 'r') { retrainRequest = true; }
    else if (c == 'X' || c == 'x') { equalizerOn = false; resetLinkStats(); eyeCount = 0; }
    else if (c == 'N' || c == 'n') { equalizerOn = true; resetLinkStats(); eyeCount = 0; }
    else if (c == 'H' || c == 'h') { channelId ^= 1; resetLinkStats(); eyeCount = 0; }
  }
  if (retrainRequest) {
    retrainRequest = false;
    uint32_t keepLfsr = qpskEq.scrambler_lfsr;       // keep TX scrambler in step
    rlEqInit(&qpskEq);
    qpskEq.scrambler_lfsr = keepLfsr;
    resetLinkStats();
    eyeCount = 0;                                    // no eye samples from before the reset
  }
  uint32_t ticks;
  noInterrupts(); ticks = tickCount; interrupts();
  uint32_t pending = ticks - processedTicks;
  if (pending == 0) return;
  if (pending > 1) {                       // processing fell behind: skip, but count it
    missedSamples += pending - 1;
    processedTicks = ticks - 1;
  }
  processedTicks++;
  processSample(millis());
}
