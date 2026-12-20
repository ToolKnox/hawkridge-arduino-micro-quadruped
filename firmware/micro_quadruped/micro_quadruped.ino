// Micro Quadruped firmware by Hawkridge (MIT licence, see ../LICENSE).
// Board: Arduino Uno (FQBN arduino:avr:uno) with a Sensor Shield V5 and 12 MG90S servos.
// Talk to it with the Serial Monitor at 115200 baud, line ending "Newline". Type ? for the command list.
//
// This file only connects the hardware: serial bytes in, EEPROM bytes, and servo pulses out.
// Everything the robot decides is in quad_core.h (shared with the host tests).

#include <Servo.h>
#include <EEPROM.h>
#include "quad_config.h"
#include "quad_core.h"

class UnoPort : public quad::Port {
 public:
  void put(char c) override { Serial.write(c); }
  uint8_t romRead(uint16_t addr) override { return EEPROM.read(addr); }
  void romWrite(uint16_t addr, uint8_t value) override { EEPROM.update(addr, value); }
};

static UnoPort port;
static quad::Robot robot(port);
static Servo servos[12];
static uint16_t live = 0;          // channels this sketch has attached
static int lastPulse[12];

// Same angle-to-pulse scale as Servo::write(): 0 deg = 544 us, 180 deg = 2400 us.
static int pulseFor(float deg) {
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  return 544 + (int)(deg * (2400.0f - 544.0f) / 180.0f + 0.5f);
}

static void applyServos() {
  const uint16_t want = robot.attachedMask();
  for (uint8_t i = 0; i < 12; i++) {
    const uint16_t bit = (uint16_t)1 << i;
    const int us = pulseFor(robot.servoDeg(i));
    if ((want & bit) && !(live & bit)) {
      servos[i].writeMicroseconds(us);  // pulse width first: attach() keeps it, so the servo starts at the pose
      servos[i].attach(QC_SERVO_PIN[i]);
      live |= bit;
      lastPulse[i] = us;
    } else if (!(want & bit) && (live & bit)) {
      servos[i].detach();
      live &= (uint16_t)~bit;
    } else if ((live & bit) && us != lastPulse[i]) {
      servos[i].writeMicroseconds(us);
      lastPulse[i] = us;
    }
  }
}

void setup() {
  // No servo is attached here: the legs stay limp until STAND, WALK, BACK, ZERO or ASSEMBLY.
  Serial.begin(QC_BAUD);
  robot.boot(millis());
}

void loop() {
  while (Serial.available() > 0) robot.feed((char)Serial.read(), millis());
  robot.tick(millis());
  applyServos();
}
