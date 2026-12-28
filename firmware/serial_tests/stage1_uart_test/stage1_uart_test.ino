/*
 * ============================================================================
 *  STAGE 1-2 : Serial link test for STM32F407G-DISC1 (board MB997)
 *  Digital Stethoscope + ECG project
 * ============================================================================
 *
 *  WHY THE OLD SETUP FAILED
 *   - UM1472 section 6.1.3: the ST-LINK/V2-A Virtual COM Port (ST-LINK MCU U2,
 *     pin 12 = ST-LINK_TX, pin 13 = ST-LINK_RX) is NOT connected to any USART
 *     of the STM32F407. COM5 exists, but nothing from the F407 reaches it.
 *   - The "Adafruit Feather STM32F405" variant assumes a 12 MHz crystal and
 *     puts Serial on USART3 (PB10/PB11). The DISC1 has an 8 MHz crystal, so the
 *     core ran at 112 MHz instead of 168 MHz and every baud rate was wrong.
 *     That variant never creates Serial2, hence "undefined reference to Serial2".
 *
 *  THIS SKETCH WORKS WITH EITHER BOARD-MENU OPTION
 *   A) USB support = "CDC (generic 'Serial' supersede U(S)ART)"   [recommended]
 *        Serial  = SerialUSB  -> micro-USB "USB USER" connector (PA11/PA12)
 *                               -> appears as a NEW COM port on Windows
 *        Serial2 = USART2 PA2(TX)/PA3(RX) also gets a copy of the output
 *   B) USB support = "None"
 *        Serial  = Serial2 = USART2 PA2(TX)/PA3(RX)
 *        reaches COM5 ONLY if flying wires are fitted to ST-LINK U2 pins 12/13
 *
 *  REQUIRED BOARD SETTINGS (Tools menu)
 *   Board ................ STM32 MCU based boards > Discovery
 *   Board part number .... STM32F407G-DISC1
 *   U(S)ART support ...... Enabled (generic 'Serial')
 *   USB support .......... CDC (generic 'Serial' supersede U(S)ART)   (option A)
 *   Upload method ........ STM32CubeProgrammer (SWD)
 *   Port ................. the NEW "USB Serial Device (COMx)" (option A)
 *
 *  LIBRARIES: none (STM32duino core only)
 *  SENSOR PINS: not used in this test (PA0/PA1 untouched)
 *
 *  LEDs (on-board, from the variant file)
 *   Green  PD12 : heartbeat, toggles every 500 ms (1 Hz blink) -> firmware alive
 *   Orange PD13 : toggles on every received character         -> RX path works
 *   Red    PD14 : ON if SystemCoreClock != 168 MHz             -> wrong variant
 *   Blue   PD15 : ON once the banner has been sent
 * ============================================================================
 */

#include <Arduino.h>

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------
static const uint32_t SERIAL_BAUD       = 115200;  // ignored by USB CDC, used by USART2
static const uint32_t HEARTBEAT_MS      = 500;
static const uint32_t STATUS_PERIOD_MS  = 1000;
static const uint32_t USB_WAIT_MS       = 3000;    // max wait for the PC to open the port
static const uint32_t EXPECTED_SYSCLK   = 168000000UL;

// Mirror output to USART2 when Serial is USB and USART2 also exists
#if defined(HAVE_SERIALUSB) && defined(HAVE_HWSERIAL2)
  #define MIRROR_TO_USART2 1
  #define LINK_NAME "USB CDC (Serial=SerialUSB), copy on USART2 PA2/PA3"
#elif defined(HAVE_SERIALUSB)
  #define MIRROR_TO_USART2 0
  #define LINK_NAME "USB CDC (Serial=SerialUSB)"
#elif defined(HAVE_HWSERIAL2)
  #define MIRROR_TO_USART2 0
  #define LINK_NAME "USART2 PA2=TX PA3=RX (Serial=Serial2)"
#else
  #error "No usable Serial: set U(S)ART support = Enabled (generic 'Serial') and/or USB support = CDC"
#endif

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------
static uint32_t lastHeartbeat = 0;
static uint32_t lastStatus    = 0;
static uint32_t statusCount   = 0;
static uint32_t rxCount       = 0;

// ---------------------------------------------------------------------------
// Output helper: same text to every active link
// ---------------------------------------------------------------------------
static void sendLine(const char *text)
{
  Serial.println(text);
#if MIRROR_TO_USART2
  Serial2.println(text);
#endif
}

// ---------------------------------------------------------------------------
// Hardware initialisation
// ---------------------------------------------------------------------------
static void initializeLeds()
{
  pinMode(LED_GREEN,  OUTPUT);
  pinMode(LED_ORANGE, OUTPUT);
  pinMode(LED_RED,    OUTPUT);
  pinMode(LED_BLUE,   OUTPUT);
  digitalWrite(LED_GREEN,  LOW);
  digitalWrite(LED_ORANGE, LOW);
  digitalWrite(LED_RED,    LOW);
  digitalWrite(LED_BLUE,   LOW);
}

static void initializeSerial()
{
  Serial.begin(SERIAL_BAUD);
#if MIRROR_TO_USART2
  Serial2.begin(SERIAL_BAUD);
#endif

  // USB CDC: wait (bounded) for the Serial Monitor to open the port so the
  // banner is not lost. For a hardware UART, operator bool() is always true.
  const uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < USB_WAIT_MS) {
    // Fast green blink while waiting
    digitalWrite(LED_GREEN, (millis() / 100) & 1);
  }
}

static void printBanner()
{
  char buf[96];

  sendLine("");
  sendLine("==============================================");
  sendLine(" STM32F407G-DISC1 serial link test (Stage 1-2)");
  sendLine("==============================================");

  snprintf(buf, sizeof(buf), "Link        : %s", LINK_NAME);
  sendLine(buf);

  snprintf(buf, sizeof(buf), "SYSCLK (Hz) : %lu", (unsigned long)SystemCoreClock);
  sendLine(buf);
  snprintf(buf, sizeof(buf), "HCLK   (Hz) : %lu", (unsigned long)HAL_RCC_GetHCLKFreq());
  sendLine(buf);
  snprintf(buf, sizeof(buf), "PCLK1  (Hz) : %lu", (unsigned long)HAL_RCC_GetPCLK1Freq());
  sendLine(buf);
  snprintf(buf, sizeof(buf), "PCLK2  (Hz) : %lu", (unsigned long)HAL_RCC_GetPCLK2Freq());
  sendLine(buf);

  if (SystemCoreClock == EXPECTED_SYSCLK) {
    sendLine("Clock check : OK (168 MHz, DISC1 variant active)");
  } else {
    sendLine("Clock check : FAIL (expected 168000000) -> check Board part number");
    digitalWrite(LED_RED, HIGH);
  }

  sendLine("Type any character and press Send: it will be echoed back.");
  sendLine("----------------------------------------------");
  digitalWrite(LED_BLUE, HIGH);
}

// ---------------------------------------------------------------------------
// Periodic tasks (non-blocking, millis()-scheduled; fine for a link test)
// ---------------------------------------------------------------------------
static void updateHeartbeat(uint32_t now)
{
  if (now - lastHeartbeat >= HEARTBEAT_MS) {
    lastHeartbeat += HEARTBEAT_MS;
    digitalWrite(LED_GREEN, !digitalRead(LED_GREEN));
  }
}

static void sendStatus(uint32_t now)
{
  if (now - lastStatus >= STATUS_PERIOD_MS) {
    lastStatus += STATUS_PERIOD_MS;
    statusCount++;
    char buf[80];
    snprintf(buf, sizeof(buf), "t_ms=%lu count=%lu rx_bytes=%lu",
             (unsigned long)now, (unsigned long)statusCount, (unsigned long)rxCount);
    sendLine(buf);
  }
}

static void echoFrom(Stream &port, const char *portName)
{
  while (port.available() > 0) {
    int c = port.read();
    if (c < 0) break;
    if (c == '\r' || c == '\n') continue;    // ignore line endings
    rxCount++;
    digitalWrite(LED_ORANGE, !digitalRead(LED_ORANGE));
    char buf[64];
    snprintf(buf, sizeof(buf), "echo[%s]: '%c' (0x%02X)",
             portName, (c >= 32 && c < 127) ? c : '?', c);
    sendLine(buf);
  }
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------
void setup()
{
  initializeLeds();
  initializeSerial();
  printBanner();
  lastHeartbeat = millis();
  lastStatus    = lastHeartbeat;
}

void loop()
{
  const uint32_t now = millis();
  updateHeartbeat(now);
  sendStatus(now);
  echoFrom(Serial, "Serial");
#if MIRROR_TO_USART2
  echoFrom(Serial2, "USART2");
#endif
}
