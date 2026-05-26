#include "movement.hpp"
#include "parser.hpp"

MotionCore motion;
GCodeParser parser(motion);
bool commandIssued = false;

void setup() { Serial.begin(9600); }

void loop() {
  while (commandIssued) {
    motion.loop();
    if (motion.isStationary()) {
      Serial.write("OK.");
      commandIssued = false;
    }
  }

  static char line[64];
  static uint8_t idx = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line[idx] = '\0';
      if (idx > 0) {
        if (parser.processLine(line)) {
          commandIssued = true;
        }
      }
      idx = 0;
    } else if (c != '\r') {
      if (idx < sizeof(line) - 1)
        line[idx++] = c;
    }
  }
}
