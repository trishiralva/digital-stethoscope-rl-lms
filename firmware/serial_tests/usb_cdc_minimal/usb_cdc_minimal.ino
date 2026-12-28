// Minimal USB serial test for STM32F407G-DISC1
#include <Arduino.h>

// Stops the build with a clear message if the wrong board is selected
#if !defined(ARDUINO_DISCO_F407VG)
  #error "Wrong board! Tools > Board > STM32 MCU based boards > Discovery, then Board part number > STM32F407G-DISC1"
#endif

const uint32_t GREEN_LED = PD12;   // on-board green LED
uint32_t counter = 0;

void setup() {
  pinMode(GREEN_LED, OUTPUT);
  Serial.begin(115200);            // USB CDC: baud value is ignored
}

void loop() {
  digitalWrite(GREEN_LED, !digitalRead(GREEN_LED));  // blink = alive
  Serial.print("Hello from STM32F407  count=");
  Serial.print(counter++);
  Serial.print("  SYSCLK=");
  Serial.println(SystemCoreClock);

  while (Serial.available()) {     // echo anything you type
    char c = Serial.read();
    Serial.print("You typed: ");
    Serial.println(c);
  }
  delay(500);
}
