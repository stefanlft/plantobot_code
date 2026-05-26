#ifndef PARSER_H
#define PARSER_H

#include "movement.hpp"

class GCodeParser {
public:
  GCodeParser(MotionCore &motion);

  bool processLine(const char *line);

private:
  MotionCore &motion;
  double modalFeedrate;

  static bool isDigit(char c);
  static char toUpper(char c);
  static double parseNumber(const char *&p);
  void skipWhitespace(const char *&p);
};

#endif
