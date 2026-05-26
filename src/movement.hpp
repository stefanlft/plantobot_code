#ifndef MOVEMENT_H
#define MOVEMENT_H

#include "config.h"
#include "pins.h"
#include <AccelStepper.h>
#include <MultiStepper.h>

/// @brief High-level motion controller for a 3-axis Cartesian machine.
///
/// Wraps three AccelStepper instances (X, Y, Z) plus a MultiStepper for
/// coordinated multi-axis moves.  Operates in mm / mm-min coordinates
/// and converts to steps internally using the calibration constants in
/// config.h.
///
/// Homing uses limit-switch endstops (active-LOW, INPUT_PULLUP).
/// After homing, setPinsInverted() is applied so that positive
/// coordinates always correspond to positive physical travel.
///
/// Typical usage:
/// @code
///   MotionCore motion;
///   void setup() {
///     Serial.begin(9600);
///     motion.homeSequence();
///   }
///   void loop() {
///     motion.loop();
///     if (motion.isStationary())
///       motion.goTo(100, 100, 10);
///   }
/// @endcode
class MotionCore {
public:
  /// Construct stepper objects (initialiser list) and configure pins/speed.
  MotionCore()
      : stepperX(AccelStepper::DRIVER, PIN_X_STEP, PIN_X_DIR),
        stepperY(AccelStepper::DRIVER, PIN_Y_STEP, PIN_Y_DIR),
        stepperZ(AccelStepper::DRIVER, PIN_Z_STEP, PIN_Z_DIR) {

    pinMode(PIN_X_STOP, INPUT_PULLUP);
    pinMode(PIN_Y_STOP, INPUT_PULLUP);
    pinMode(PIN_Z_STOP, INPUT_PULLUP);

    pinMode(ENABLE, OUTPUT);
    digitalWrite(ENABLE, LOW);

    stepperX.setMaxSpeed(XY_SPEED);
    stepperY.setMaxSpeed(XY_SPEED);
    stepperZ.setMaxSpeed(Z_SPEED);

    steppers.addStepper(stepperX);
    steppers.addStepper(stepperY);
    steppers.addStepper(stepperZ);
  }

  ~MotionCore() {}

  // ── Public API ────────────────────────────────────────────────

  /// Run the full 3-axis homing sequence (Z → X → Y).
  void homeSequence();

  /// Home a single axis by probing its limit switch.
  /// @param axis     'x', 'y', or 'z' (case-insensitive)
  /// @param homeSpeed  Approach speed in steps/s (typ. XY_SPEED * 0.5)
  void homeAxis(char axis, float homeSpeed);

  /// Move to absolute position (mm) at a given feedrate (mm/min).
  /// @return true if the move was queued, false if not homed.
  bool goTo(double x, double y, double z, double feedrate);

  /// Move to absolute position (mm) using the previously-set feedrate.
  bool goTo(double x, double y, double z);

  /// @return true when all axes have reached their target positions.
  bool isStationary();

  /// Enable or disable all stepper drivers.
  /// @param enable  true = motors energised, false = freewheel
  void enableMotors(bool enable = true);

  /// @return Current estimated position of each axis (mm).
  double getX() { return currentX; }
  double getY() { return currentY; }
  double getZ() { return currentZ; }

  /// Must be called once per Arduino loop().
  /// Advances multi-axis motion one step per call and updates currentX/Y/Z.
  void loop();

private:
  AccelStepper stepperX;
  AccelStepper stepperY;
  AccelStepper stepperZ;

  MultiStepper steppers;

  bool isHomed = false;
  double currentFeed = 0.0;
  double currentX = 0.0, currentY = 0.0, currentZ = 0.0;
  double targetX = 0.0, targetY = 0.0, targetZ = 0.0;
};

#endif