#include <Wire.h>
#include "Adafruit_VL6180X.h"
#include "SPI.h"
#include "Adafruit_GFX.h"
#include "Adafruit_ILI9341.h"

Adafruit_VL6180X vl = Adafruit_VL6180X();

// TFT pins
#define TFT_CS  5
#define TFT_DC  2
#define TFT_RST 4

Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS, TFT_DC, TFT_RST);

// pins
#define SDA    14
#define SCL    27
#define STEP1  25
#define DIR1   32
#define STEP2  26
#define DIR2   33
#define YELLOW 12
#define GREEN  13

// constants
const float K            = 4.537;
const float MAX_COMP     = 50.0;
const float INCREMENT    = 0.05;
const int   REPS         = 10;
const float THRESHOLD    = 8.0;
const int   STEPS_PER_MM = 100;
const int   SAMPLES      = 10;
const float SPEED        = 0.8;
const float MCF          = 100.0;

// globals
float DCF          = 0;
float ratio        = 0;
float lowerBound   = 0;
float upperBound   = 0;
float targetForce  = 0;
float baseline     = 0;
float currentDisp  = 0;
bool  sessionActive = false;

// distance
float Distance() {
  float sum = 0;
  int valid = 0;
  for (int i = 0; i < SAMPLES; i++) {
    uint8_t range = vl.readRange();
    if (vl.readRangeStatus() == VL6180X_ERROR_NONE) { sum += range; valid++; }
    delay(10);
  }
  if (valid == 0) return baseline;
  return sum / valid;
}

// force
float Force() {
  float disp = baseline - Distance();
  if (disp < 0) disp = 0;
  if (disp > MAX_COMP) disp = MAX_COMP;
  return K * disp;
}

// LEDs
void LED(float force) {
  if (!sessionActive) {
    digitalWrite(GREEN, LOW); digitalWrite(YELLOW, LOW);
    return;
  }
  if (force < lowerBound) {
    digitalWrite(GREEN, LOW);  digitalWrite(YELLOW, HIGH);
  } else if (force <= upperBound) {
    digitalWrite(GREEN, HIGH); digitalWrite(YELLOW, LOW);
  } else {
    digitalWrite(GREEN, LOW);  digitalWrite(YELLOW, LOW);
  }
}

// grip detection
bool ValidGrip() {
  int count = 0;
  for (int i = 0; i < 10; i++) {
    if (Force() > THRESHOLD) count++;
    delay(20);
  }
  return count >= 7;
}

// DCF measurement
float MeasureDCF(int duration_ms) {
  unsigned long start = millis();
  float peak = 0;
  while (millis() - start < duration_ms) {
    float f = Force();
    if (f > THRESHOLD && f > peak) peak = f;
    delay(20);
  }
  return peak;
}

// motor
void Move(float target_mm) {
  float delta = target_mm - currentDisp;
  int steps = abs(delta) * STEPS_PER_MM;
  digitalWrite(DIR1, delta > 0 ? HIGH : LOW);
  digitalWrite(DIR2, delta > 0 ? LOW  : HIGH);
  int delay_us = 1000000.0 / (SPEED * STEPS_PER_MM) / 2.0;
  for (int i = 0; i < steps; i++) {
    digitalWrite(STEP1, HIGH); digitalWrite(STEP2, HIGH);
    delayMicroseconds(delay_us);
    digitalWrite(STEP1, LOW);  digitalWrite(STEP2, LOW);
    delayMicroseconds(delay_us);
    if (i < 1000 || i > steps - 1000) delayMicroseconds(delay_us);
  }
  currentDisp = target_mm;
}

// TFT summary
void ShowSummary(bool inflamed, float peak, float dcf, float mcf) {
  float percentDiff = ((dcf - mcf) / mcf) * 100.0;

  // Screen 1: inflamed or non-inflamed
  tft.fillScreen(ILI9341_BLACK);
  tft.setCursor(10, 60);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);
  tft.print("Today you were\n");
  if (inflamed) {
    tft.setTextColor(ILI9341_RED);
    tft.print("INFLAMED.");
  } else {
    tft.setTextColor(ILI9341_GREEN);
    tft.print("NON-INFLAMED.");
  }
  delay(4000);

  // Screen 2: session peak force
  tft.fillScreen(ILI9341_BLACK);
  tft.setCursor(10, 60);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.print("Session peak:\n");
  tft.print((int)peak);
  tft.print(" N");
  delay(4000);

  // Screen 3: DCF vs MCF percentage difference
  tft.fillScreen(ILI9341_BLACK);
  tft.setCursor(10, 60);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  if (percentDiff < 0) {
    tft.print("Your grip was\n");
    tft.print(abs((int)percentDiff));
    tft.print("% lower\nthan your best.");
  } else {
    tft.print("Your grip was\n");
    tft.print((int)percentDiff);
    tft.print("% higher\nthan your best.");
  }
  delay(4000);

  tft.fillScreen(ILI9341_BLACK);
}

// setup
void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(SDA, SCL);
  if (!vl.begin()) { Serial.println("ToF FAILED"); while (1); }

  tft.begin();
  tft.setRotation(1);
  tft.fillScreen(ILI9341_BLACK);

  pinMode(STEP1, OUTPUT); pinMode(DIR1, OUTPUT);
  pinMode(STEP2, OUTPUT); pinMode(DIR2, OUTPUT);
  pinMode(YELLOW, OUTPUT); pinMode(GREEN, OUTPUT);
  digitalWrite(GREEN, LOW); digitalWrite(YELLOW, LOW);

  delay(3000);
  baseline = Distance();
}

// main loop
void loop() {

  // Stage 1: DCF measurement
  sessionActive = false;
  DCF = MeasureDCF(5000);
  if (DCF < THRESHOLD) return;

  // Stage 2: zone classification
  ratio = DCF / MCF;
  bool inflamed = ratio < 0.86;
  if (inflamed) {
    lowerBound = 0.30 * MCF;
    upperBound = 0.50 * MCF;
  } else {
    lowerBound = 0.60 * MCF;
    upperBound = 0.80 * MCF;
  }

  // Stage 3: move to lower bound
  Move(lowerBound / K);
  targetForce = lowerBound;

  // Stage 4: rep loop
  sessionActive = true;
  int repCount = 0;
  float sessionPeak = 0;

  while (repCount < REPS) {
    while (!ValidGrip()) { LED(Force()); delay(20); }

    float peakForce = 0;
    while (Force() >= THRESHOLD) {
      float f = Force();
      LED(f);
      if (f > peakForce) peakForce = f;
      delay(20);
    }

    if (peakForce > sessionPeak) sessionPeak = peakForce;
    repCount++;

    if (repCount < REPS) {
      targetForce += INCREMENT * MCF;
      if (targetForce > upperBound) targetForce = upperBound;
      Move(targetForce / K);
    }
  }

  // Stage 5: session complete
  Move(0);
  sessionActive = false;
  digitalWrite(GREEN, LOW);
  digitalWrite(YELLOW, LOW);

  ShowSummary(inflamed, sessionPeak, DCF, MCF);

  delay(10000);
}