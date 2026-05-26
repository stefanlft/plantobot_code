#include "movement.hpp"
#include "parser.hpp"

MotionCore motion;
GCodeParser parser(motion);

void setup() {
  Serial.begin(9600);
}

void loop() {
  motion.loop();

  static char line[64];
  static uint8_t idx = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line[idx] = '\0';
      if (idx > 0) {
        parser.processLine(line);
      }
      idx = 0;
    } else if (c != '\r') {
      if (idx < sizeof(line) - 1)
        line[idx++] = c;
    }
  }
}
