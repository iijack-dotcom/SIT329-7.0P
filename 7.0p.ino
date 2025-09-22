// SIT329 7.0P — NTC + ADC demo for Nano 33 IoT (SAMD21)
// Student: Jack
// Board: Arduino Nano 33 IoT (SAMD21G18A)
// Sensor: 10 kΩ NTC thermistor on A0 (divider to 3.3 V)
// - 100 Hz single-shot (polling)
// - ~250 Hz free-run (interrupt + ring buffer)

#include "ADC_DEAKIN.h"
#include <math.h>

// Thermistor divider: 3.3V -- 10k (R_FIXED) -- Vout -- NTC -- GND   (Vout -> A0)
static const int   ADCMAX = 4095;     // 12-bit
static const float R_FIXED= 10000.0f; // 10k pull-up
static const float R0     = 10000.0f; // NTC 10k @ 25°C
static const float BETA   = 3950.0f;  // typical
static const float T0     = 273.15f + 25.0f;

float ntcCelsius(uint16_t code) {
  if (code == 0) code = 1;
  if (code >= ADCMAX) code = ADCMAX - 1;
  float r_ntc = R_FIXED * ((float)code / (float)(ADCMAX - code));
  float invT = (1.0f / T0) + (1.0f / BETA) * logf(r_ntc / R0);
  return (1.0f / invT) - 273.15f;
}

// A0 / PA02 / AIN[0]
ADC_DEAKIN adc(ADC_INPUTCTRL_MUXPOS_PIN0);

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  Serial.println("=== SIT329 7.0P — NTC + ADC_DEAKIN ===");
  Serial.println("Student: Jack");
  Serial.println("Wiring: 3.3V -- 10k -- Vout -- NTC -- GND ; Vout -> A0");
  Serial.println("-------------------------------------------------------");

  // -------- 2a) 100 Hz single-shot (polling) --------
  adc.begin(ADC_DEAKIN::SINGLE_SHOT, 100);
  Serial.print("Single-shot target: 100 Hz, configured ~");
  Serial.print(adc.effectiveFs()); Serial.println(" Hz");

  const int N1 = 100;
  uint32_t t0 = millis();
  for (int i = 0; i < N1; ++i) {
    uint16_t code = adc.readSingleBlocking();
    if ((i % 10) == 0) {
      Serial.print("SS code="); Serial.print(code);
      Serial.print("  Temp="); Serial.print(ntcCelsius(code), 2); Serial.println(" C");
    }
    delay(10); // ~100 Hz trigger
  }
  float eff1 = (float)N1 / ((millis() - t0) / 1000.0f);
  Serial.print("Measured single-shot rate ≈ "); Serial.print(eff1, 1); Serial.println(" Hz");

  adc.stop();

  // -------- 2b) ~250 Hz continuous (free-run + ISR) --------
  adc.begin(ADC_DEAKIN::CONTINUOUS, 250);
  Serial.print("Free-run target: 250 Hz, configured ~");
  Serial.print(adc.effectiveFs()); Serial.println(" Hz");

  uint32_t t1 = millis();
  uint32_t cnt = 0;
  uint16_t s;
  while (millis() - t1 < 2000) { // ~2 s window
    if (adc.readFromBuffer(s)) {
      ++cnt;
      if ((cnt % 50) == 0) {
        Serial.print("FR code="); Serial.print(s);
        Serial.print("  Temp="); Serial.print(ntcCelsius(s), 2); Serial.println(" C");
      }
    }
  }
  float eff2 = (float)cnt / 2.0f;
  Serial.print("Measured free-run rate ≈ "); Serial.print(eff2, 1); Serial.println(" Hz");

  adc.stop();
  Serial.println("Done.");
}

void loop() { }
