# Stage 1–2: Board configuration and serial link (STM32F407G-DISC1)

## Findings (verified against sources)

| Question | Answer | Source |
|---|---|---|
| Is ST-LINK VCP (COM5) wired to the F407? | **No.** UM1472 §6.1.3: VCP is on ST-LINK MCU U2 pin 12 (ST-LINK_TX) and pin 13 (ST-LINK_RX), "not connected to the USART of the STM32F407". No solder bridge enables it; ST's options are a USB-UART dongle or flying wires. | UM1472 Rev 7 §6.1.3, Fig. 6 |
| Which USART does ST intend? | USART2: PA2 = TX (P1 pin 14), PA3 = RX (P1 pin 13) | UM1472 §6.1.3 |
| Correct Arduino board | Board: **Discovery**, part number **STM32F407G-DISC1** (`DISCO_F407VG`) | stm32duino `boards.txt` |
| What is `Serial` on that variant? | `SERIAL_UART_INSTANCE 2` → `Serial` is a macro for `Serial2` = USART2, PA3 RX / PA2 TX | `variant_DISCO_F407VG.h`, `cores/arduino/WSerial.h` |
| Why `Serial2` was undefined | Feather F405 variant uses `SERIAL_UART_INSTANCE 3` (PB10/PB11) so only `Serial3` exists | `variant_FEATHER_F405.h` |
| Hidden bug from Feather variant | Feather PLL assumes 12 MHz HSE (PLLM=6). DISC1 has 8 MHz → SYSCLK 112 MHz, all baud rates/timing ×2/3, USB clock wrong. DISC1 variant: PLLM=8, N=336, P=2, Q=7 → 168 MHz, USB 48 MHz | variant `.cpp` files |
| Explicit `HardwareSerial(PA3, PA2)` needed? | No. On the DISC1 variant `Serial` already is USART2 on PA3/PA2. It still would not reach COM5 without wires. | — |

## Options for getting data to the PC (no USB-TTL adapter)

**A. USB CDC on the board's micro-USB "USB USER" connector (recommended).**
USB OTG FS (PA11/PA12), no soldering, no adapter, 12 Mbit/s full speed (≫ 115200 baud; good for streaming 2 ch × 500 Hz later).
Needs a second cable: mini-USB (ST-LINK) stays for power + SWD upload, micro-USB goes to the PC.
Windows 11 shows it as "USB Serial Device (COMx)" (new number, not COM5).

**B. Flying wires to make COM5 work.**
- U2 pin 12 (ST-LINK_TX) → PA3 (P1 pin 13, USART2_RX)
- U2 pin 13 (ST-LINK_RX) ← PA2 (P1 pin 14, USART2_TX)
- TX-only needs just the second wire.
U2 is a 0.5 mm-pitch QFP; risk of bridging/lifting pins on the ST-LINK chip.
Board settings: USB support = None, Port = COM5.

**C. External USB-UART on PA2/PA3** — excluded by you.

## Pin notes for Stage 3 (no changes made)
- In the DISC1 variant, **A0 = PC2 and A1 = PC4**, not PA0/PA1. PA0 = A15, PA1 = A5. Use `analogRead(PA0)` / `analogRead(PA1)`.
- **PA0 is the blue USER button (B1)** (`USER_BTN PA0` in the variant; UM1472 user button). The button's on-board network loads the MAX9814 output. Decide in Stage 3 whether to keep PA0 or move the mic to a free ADC pin.
- PA2/PA3 (USART2) and PA11/PA12 (USB) stay free of sensors.

## Test procedure (sketch `stage1_uart_test`)
1. Set board menu as in the sketch header. Upload over SWD.
2. Liveness without any PC link: green LED blinks at 1 Hz (on 0.5 s / off 0.5 s). Time 10 blinks ≈ 10 s. Red LED ON = clock not 168 MHz → wrong board part number.
3. Open Serial Monitor on the new COM port (option A) or COM5 (option B), 115200 baud, line ending any. Press the black RESET button if the banner was missed.
4. Expected:
```
==============================================
 STM32F407G-DISC1 serial link test (Stage 1-2)
==============================================
Link        : USB CDC (Serial=SerialUSB), copy on USART2 PA2/PA3
SYSCLK (Hz) : 168000000
HCLK   (Hz) : 168000000
PCLK1  (Hz) : 42000000
PCLK2  (Hz) : 84000000
Clock check : OK (168 MHz, DISC1 variant active)
Type any character and press Send: it will be echoed back.
----------------------------------------------
t_ms=1001 count=1 rx_bytes=0
t_ms=2001 count=2 rx_bytes=0
```
5. Echo test: send `abc` → three `echo[Serial]: 'a' (0x61)` lines, orange LED toggles each byte, `rx_bytes` increases.
6. Option B only, wire check: with only the PA2 wire, output appears on COM5; echo needs the PA3 wire too.

## Safety
While testing with ECG electrodes later, the board is galvanically tied to the PC through USB. Only use a battery-powered laptop unplugged from mains (or a USB isolator) when electrodes are on a person.
