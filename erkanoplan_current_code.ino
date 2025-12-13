#include <Arduino.h>
#include <HardwareSerial.h>
#include <ESP32Servo.h>
#include <AlfredoCRSF.h>

#define PIN_CRSF_RX  16   // RX2 
#define PIN_CRSF_TX  17   // TX2 

#define PIN_ESC_L    33   // left motor
#define PIN_ESC_R    32   // right motor
#define PIN_AIL_L    25   // left ail
#define PIN_AIL_R    26   // right ail 
#define PIN_RUD      14   // rudder
#define PIN_ELE      27   // elevator

#define NEUTRAL_ESC_L   1000
#define NEUTRAL_ESC_R   1000

#define NEUTRAL_AIL_L   1500
#define NEUTRAL_AIL_R   1500 
#define NEUTRAL_RUD     1500 
#define NEUTRAL_ELE     1500

#define MAX_DEFLECTION  400

#define CH_ELE   2   // in fact aileron
#define CH_AIL   1   // in fact elevator
#define CH_THR   3   // throttle
#define CH_RUD   4   // rudder


HardwareSerial crsfSerial(1); 
AlfredoCRSF    crsf;

enum OutIndex {
  OUT_ESC_L = 0,
  OUT_ESC_R,
  OUT_AIL_L,
  OUT_AIL_R,
  OUT_RUD,
  OUT_ELE,
  OUT_COUNT
};

struct SmoothOut {
  Servo servo;
  int   currentUs;
  int   targetUs;
};

SmoothOut outs[OUT_COUNT];

static inline int clampUs(int us) {
  if (us < 1000) us = 1000;
  if (us > 2000) us = 2000;
  return us;
}

int applyCenteredChannel(int chUs, int neutralUs, bool inverted = false) {
  if (chUs < 900 || chUs > 2100) return neutralUs;

  int delta = chUs - 1500; 
  if (delta >  MAX_DEFLECTION)  delta =  MAX_DEFLECTION;
  if (delta < -MAX_DEFLECTION)  delta = -MAX_DEFLECTION;

  if (inverted) delta = -delta;

  int out = neutralUs + delta;
  return clampUs(out);
}

void initOutputs() {
  outs[OUT_ESC_L].servo.attach(PIN_ESC_L, 1000, 2000);
  outs[OUT_ESC_R].servo.attach(PIN_ESC_R, 1000, 2000);
  outs[OUT_AIL_L].servo.attach(PIN_AIL_L, 1000, 2000);
  outs[OUT_AIL_R].servo.attach(PIN_AIL_R, 1000, 2000);
  outs[OUT_RUD].servo.attach(PIN_RUD,     1000, 2000);
  outs[OUT_ELE].servo.attach(PIN_ELE,     1000, 2000);

  outs[OUT_ESC_L].currentUs = outs[OUT_ESC_L].targetUs = NEUTRAL_ESC_L;
  outs[OUT_ESC_R].currentUs = outs[OUT_ESC_R].targetUs = NEUTRAL_ESC_R;
  outs[OUT_AIL_L].currentUs = outs[OUT_AIL_L].targetUs = NEUTRAL_AIL_L;
  outs[OUT_AIL_R].currentUs = outs[OUT_AIL_R].targetUs = NEUTRAL_AIL_R;
  outs[OUT_RUD].currentUs   = outs[OUT_RUD].targetUs   = NEUTRAL_RUD;
  outs[OUT_ELE].currentUs   = outs[OUT_ELE].targetUs   = NEUTRAL_ELE;
  for (int i = 0; i < OUT_COUNT; ++i) {
    outs[i].servo.writeMicroseconds(outs[i].currentUs);
  }
}

void updateOutputsSmooth() {
  for (int i = 0; i < OUT_COUNT; ++i) {
    // if (i == OUT_ESC_L || i == OUT_ESC_R) {
    //   // плавний ESC
    //   int step = 2;
    //   int cur = outs[i].currentUs;
    //   int tgt = outs[i].targetUs;

    //   if (cur < tgt) {
    //     cur += step;
    //     if (cur > tgt) cur = tgt;
    //   } else if (cur > tgt) {
    //     cur -= step;
    //     if (cur < tgt) cur = tgt;
    //   }
    //   outs[i].currentUs = cur;
    //   outs[i].servo.writeMicroseconds(cur);
    // } else {
      // серви – без згладжування
      outs[i].currentUs = outs[i].targetUs;
      outs[i].servo.writeMicroseconds(outs[i].currentUs);
  }
}

// -------------------- SETUP --------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  // UART для CRSF (ELRS)
  crsfSerial.begin(CRSF_BAUDRATE, SERIAL_8N1, PIN_CRSF_RX, PIN_CRSF_TX);
  if (!crsfSerial) {
    while (true) {
      Serial.println("Invalid crsfSerial configuration");
      delay(1000);
    }
  }
  crsf.begin(crsfSerial);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  initOutputs();

  Serial.println("ESP32 + ELRS (AlfredoCRSF) + плавні серви готові.");
}

void loop() {
  crsf.update();

  int usAIL = crsf.getChannel(CH_AIL);
  int usELE = crsf.getChannel(CH_ELE);
  int usTHR = crsf.getChannel(CH_THR);
  int usRUD = crsf.getChannel(CH_RUD);

  if (usTHR < 900 || usTHR > 2100) {
    usTHR = 1000;
    usAIL = 1500;
    usELE = 1500;
    usRUD = 1500;
  }

  outs[OUT_ESC_L].targetUs = clampUs(usTHR);
  outs[OUT_ESC_R].targetUs = clampUs(usTHR);

  outs[OUT_AIL_L].targetUs = applyCenteredChannel(usAIL, NEUTRAL_AIL_L, false);
  outs[OUT_AIL_R].targetUs = applyCenteredChannel(usAIL, NEUTRAL_AIL_R, true);

  outs[OUT_RUD].targetUs   = applyCenteredChannel(usRUD, NEUTRAL_RUD, false);

  outs[OUT_ELE].targetUs   = applyCenteredChannel(usELE, NEUTRAL_ELE, true);

  updateOutputsSmooth();

  // static uint32_t lastDbg = 0;
  // if (millis() - lastDbg > 250) {
  //   lastDbg = millis();
  //   Serial.print("AIL="); Serial.print(usAIL);
  //   Serial.print(" ELE="); Serial.print(usELE);
  //   Serial.print(" THR="); Serial.print(usTHR);
  //   Serial.print(" RUD="); Serial.print(usRUD);
  //   Serial.print(" | ESC_L tgt="); Serial.print(outs[OUT_ESC_L].targetUs);
  //   Serial.print(" cur=");        Serial.print(outs[OUT_ESC_L].currentUs);
  //   Serial.println();
  // }
}
