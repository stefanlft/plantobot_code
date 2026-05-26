#ifndef MOCK_MULTISTEPPER_H
#define MOCK_MULTISTEPPER_H

#include <stdint.h>
#include <stdlib.h>

#define MULTISTEPPER_MAX_STEPPERS 10

class AccelStepper;

class MultiStepper {
public:
  MultiStepper() : _num_steppers(0) {}

  boolean addStepper(AccelStepper &stepper) {
    if (_num_steppers >= MULTISTEPPER_MAX_STEPPERS)
      return false;
    _steppers[_num_steppers++] = &stepper;
    return true;
  }

  void moveTo(long absolute[]) {
    float longestTime = 0.0f;
    for (uint8_t i = 0; i < _num_steppers; i++) {
      long thisDistance = absolute[i] - _steppers[i]->currentPosition();
      float thisTime = abs(thisDistance) / _steppers[i]->maxSpeed();
      if (thisTime > longestTime)
        longestTime = thisTime;
    }
    if (longestTime > 0.0f) {
      for (uint8_t i = 0; i < _num_steppers; i++) {
        long thisDistance = absolute[i] - _steppers[i]->currentPosition();
        float thisSpeed = thisDistance / longestTime;
        _steppers[i]->moveTo(absolute[i]);
        _steppers[i]->setSpeed(thisSpeed);
      }
    }
  }

  boolean run() {
    boolean ret = false;
    for (uint8_t i = 0; i < _num_steppers; i++) {
      if (_steppers[i]->distanceToGo() != 0) {
        _steppers[i]->runSpeed();
        ret = true;
      }
    }
    return ret;
  }

  void runSpeedToPosition() {
    while (run()) {
    }
  }

  AccelStepper *_steppers[MULTISTEPPER_MAX_STEPPERS];
  uint8_t _num_steppers;
};

#endif
