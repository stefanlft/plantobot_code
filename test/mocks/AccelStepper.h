#ifndef MOCK_ACCELSTEPPER_H
#define MOCK_ACCELSTEPPER_H

#include <stdint.h>
#include <stdlib.h>

class AccelStepper {
public:
  enum MotorInterfaceType {
    FUNCTION  = 0,
    DRIVER    = 1,
    FULL2WIRE = 2,
    FULL3WIRE = 3,
    FULL4WIRE = 4,
    HALF3WIRE = 6,
    HALF4WIRE = 8
  };

  AccelStepper(uint8_t interface = AccelStepper::FULL4WIRE,
               uint8_t pin1 = 2, uint8_t pin2 = 3,
               uint8_t pin3 = 4, uint8_t pin4 = 5,
               bool enable = true)
    : _interface(interface), _pin1(pin1), _pin2(pin2),
      _currentPos(0), _targetPos(0), _speed(0.0f), _maxSpeed(1.0f) {}

  void moveTo(long absolute) {
    _targetPos = absolute;
  }

  boolean run() {
    runSpeed();
    return distanceToGo() != 0;
  }

  boolean runSpeed() {
    if (_speed == 0.0f) return false;
    if (distanceToGo() == 0) return false;
    if (_targetPos > _currentPos) _currentPos++;
    else _currentPos--;
    return true;
  }

  void setMaxSpeed(float speed) { _maxSpeed = speed; }
  float maxSpeed() { return _maxSpeed; }

  void setSpeed(float speed) { _speed = speed; }
  float speed() { return _speed; }

  long distanceToGo() { return _targetPos - _currentPos; }
  long targetPosition() { return _targetPos; }
  long currentPosition() { return _currentPos; }

  void setCurrentPosition(long pos) {
    _currentPos = pos;
    _targetPos = pos;
  }

  void setPinsInverted(bool dirInv = false, bool stepInv = false, bool enInv = false) {
    _dirInverted = dirInv;
  }

  virtual ~AccelStepper() {}

  // --- public for test inspection ---
  uint8_t _interface;
  uint8_t _pin1, _pin2;
  long _currentPos;
  long _targetPos;
  float _speed;
  float _maxSpeed;
  bool _dirInverted = false;
};

#endif
