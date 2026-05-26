#include "parser.hpp"
#include <Arduino.h>

GCodeParser::GCodeParser(MotionCore &motion)
    : motion(motion), modalFeedrate(-1.0) {}

bool GCodeParser::isDigit(char c) { return c >= '0' && c <= '9'; }

char GCodeParser::toUpper(char c) {
  if (c >= 'a' && c <= 'z')
    return c - 32;
  return c;
}

void GCodeParser::skipWhitespace(const char *&p) {
  while (*p == ' ' || *p == '\t' || *p == '\r')
    p++;
}

double GCodeParser::parseNumber(const char *&p) {
  double val = 0.0;
  bool negative = false;

  if (*p == '-') {
    negative = true;
    p++;
  } else if (*p == '+') {
    p++;
  }
  while (isDigit(*p)) {
    val = val * 10.0 + (*p - '0');
    p++;
  }
  if (*p == '.') {
    p++;
    double frac = 1.0;
    while (isDigit(*p)) {
      frac *= 0.1;
      val += (*p - '0') * frac;
      p++;
    }
  }
  if (negative)
    val = -val;
  return val;
}

bool GCodeParser::processLine(const char *line) {
  if (!line || *line == '\0')
    return false;

  double x = motion.getX();
  double y = motion.getY();
  double z = motion.getZ();

  bool hasG = false;
  int gcode = 0;
  bool hasM = false;
  int mcode = 0;
  bool hasF = false;
  double f = -1.0;

  // Skip optional line number (N-word)
  const char *p = line;
  skipWhitespace(p);
  if (toUpper(*p) == 'N') {
    p++;
    while (isDigit(*p))
      p++;
  }

  while (*p) {
    skipWhitespace(p);
    if (*p == '\0' || *p == '\n' || *p == '\r')
      break;
    if (*p == ';')
      break; // inline comment

    char letter = toUpper(*p);
    p++;

    if (*p == '\0')
      break;

    double val = parseNumber(p);

    switch (letter) {
    case 'G':
      hasG = true;
      gcode = (int)val;
      break;
    case 'M':
      hasM = true;
      mcode = (int)val;
      break;
    case 'X':
      x = val;
      break;
    case 'Y':
      y = val;
      break;
    case 'Z':
      z = val;
      break;
    case 'F':
      f = val;
      hasF = true;
      break;
    default:
      break;
    }
  }

  if (hasG) {
    switch (gcode) {
    case 0:
      // G0 – rapid move at maximum speed
      return motion.goTo(x, y, z, -1.0);
    case 1:
      // G1 – linear move at current or specified feedrate
      if (hasF)
        modalFeedrate = f;
      return motion.goTo(x, y, z, modalFeedrate);
    case 28:
      // G28 – home all axes
      motion.homeSequence();
      return true;
    default:
      return false;
    }
  }

  if (hasM) {
    switch (mcode) {
    case 17:
      // M17 – enable stepper motors
      motion.enableMotors(true);
      return true;
    case 18:
      // M18 – disable stepper motors
      motion.enableMotors(false);
      return true;
    case 101:
      // M101 – read humidity sensor (0–100 %)
      {
        int val = analogRead(PIN_HUMIDITY);
        int pct = constrain(map(val, 0, 1023, 0, 100), 0, 100);
        Serial.print("H:");
        Serial.println(pct);
        return true;
      }
    default:
      return false;
    }
  }

  return false;
}
