#include "movement.hpp"

// ── isStationary ─────────────────────────────────────────────────
// Returns true only when every axis has reached its target position.
// AccelStepper::distanceToGo() returns (target - current) in steps;
// 0 means the axis is at its destination.
bool MotionCore::isStationary() {
  return stepperX.distanceToGo() == 0 && stepperY.distanceToGo() == 0 &&
         stepperZ.distanceToGo() == 0;
}

// ── enableMotors ─────────────────────────────────────────────────
// Stepper driver boards typically use an active-LOW enable pin.
// LOW  = drivers enabled  (windings energised, holding torque)
// HIGH = drivers disabled (windings de-energised, freewheeling)
void MotionCore::enableMotors(bool enable) {
  if (enable) {
    digitalWrite(ENABLE, LOW);
  } else {
    digitalWrite(ENABLE, HIGH);
  }
}

// ── goTo (with feedrate) ─────────────────────────────────────────
// Queues a coordinated multi-axis move to absolute position (x, y, z).
// feedrate is in mm/min (G-code F-word convention).
//
// The feedrate is converted to steps/s per axis, clamped against the
// per-axis max speeds (XY_SPEED / Z_SPEED), and applied via
// setMaxSpeed().  The actual step timing is handled by MultiStepper,
// which adjusts individual axis speeds so all axes arrive simultaneously.
//
// If feedrate <= 0, the axis max speeds are reset to their defaults.
//
// Returns false (and does nothing) if the machine has not been homed.
bool MotionCore::goTo(double x, double y, double z, double feedrate) {
  if (!isHomed) {
    return false;
  }
  currentFeed = feedrate;
  targetX = x;
  targetY = y;
  targetZ = z;

  if (feedrate > 0.0) {
    double speedMmPerSec = feedrate / 60.0;

    double stepsPerSecX = speedMmPerSec * STEPS_PER_MM_X;
    double stepsPerSecY = speedMmPerSec * STEPS_PER_MM_Y;
    double stepsPerSecZ = speedMmPerSec * STEPS_PER_MM_Z;
    if (stepsPerSecX > XY_SPEED)
      stepsPerSecX = XY_SPEED;
    if (stepsPerSecY > XY_SPEED)
      stepsPerSecY = XY_SPEED;
    if (stepsPerSecZ > Z_SPEED)
      stepsPerSecZ = Z_SPEED;

    stepperX.setMaxSpeed(stepsPerSecX);
    stepperY.setMaxSpeed(stepsPerSecY);
    stepperZ.setMaxSpeed(stepsPerSecZ);
  } else {
    stepperX.setMaxSpeed(XY_SPEED);
    stepperY.setMaxSpeed(XY_SPEED);
    stepperZ.setMaxSpeed(Z_SPEED);
  }

  long positions[3] = {(long)(x * STEPS_PER_MM_X), (long)(y * STEPS_PER_MM_Y),
                       (long)(z * STEPS_PER_MM_Z)};
  steppers.moveTo(positions);
  return true;
}

// ── goTo (reuse previous feedrate) ───────────────────────────────
bool MotionCore::goTo(double x, double y, double z) {
  return goTo(x, y, z, currentFeed);
}

// ── homeAxis ─────────────────────────────────────────────────────
// Probes a single axis limit switch using a 4-phase sequence:
//
//   Phase 1 – Fast approach
//     Move toward the endstop at homeSpeed until the switch closes
//     (digitalRead == LOW on an INPUT_PULLUP pin).
//
//   Phase 2 – Back-off
//     Reverse direction at homeSpeed for 200 ms so the switch de-bounces
//     and fully releases.
//
//   Phase 3 – Slow crawl
//     Re-approach at homeSpeed / 4 for precise, repeatable trigger point.
//
//   Phase 4 – Set zero
//     Record the current physical position as coordinate 0.
//
// The direction is derived per-axis:
//   direction = -1 * DIRECTION_*   (DIRECTION_X/Y/Z from config.h)
// so that DIRECTION_X=-1 (inverted motor) homes toward negative.
//
// CAUTION: There is no timeout on the probe while-loops.  If the switch
// is disconnected or the machine homes the wrong way, it will run until
// a hardware crash or watchdog reset.
void MotionCore::homeAxis(char axis, float homeSpeed) {
  AccelStepper *stepper;
  int pinStop = -1;
  int direction = -1;

  switch (axis) {
  case 'x':
  case 'X':
    stepper = &stepperX;
    pinStop = PIN_X_STOP;
    direction *= DIRECTION_X; // -1 * DIRECTION_X
    break;

  case 'y':
  case 'Y':
    stepper = &stepperY;
    pinStop = PIN_Y_STOP;
    direction *= DIRECTION_Y;
    break;
  case 'z':
  case 'Z':
    stepper = &stepperZ;
    pinStop = PIN_Z_STOP;
    direction *= DIRECTION_Z;
    break;
  default:
    return; // Unknown axis → silently abort
  }

  // Phase 1: Fast approach toward endstop
  stepper->setSpeed(homeSpeed * direction);
  while (digitalRead(pinStop) == HIGH) {
    stepper->runSpeed();
  }

  // Phase 2: Back off to release the switch
  stepper->setSpeed(-homeSpeed * direction);
  unsigned long backOffTime = millis();
  while (millis() - backOffTime < 200) {
    stepper->runSpeed();
  }

  // Phase 3: Slow crawl for repeatable trigger point
  stepper->setSpeed((homeSpeed / 4.0) * direction);
  while (digitalRead(pinStop) == HIGH) {
    stepper->runSpeed();
  }

  // Phase 4: This physical position is now coordinate zero
  stepper->setCurrentPosition(0);
}

// ── homeSequence ─────────────────────────────────────────────────
// Homes Z first (raises/lowers to clear workspace), then X, then Y.
// After all axes are homed:
//   - isHomed flag is set (enables goTo() moves)
//   - setPinsInverted() is called so the direction-pin polarity
//     matches the coordinate convention (positive = forward).
void MotionCore::homeSequence() {
  Serial.println("Starting Homing Sequence...");

  Serial.println("Homing Z axis...");
  homeAxis('z', Z_SPEED * 0.5);

  Serial.println("Homing X axis...");
  homeAxis('x', XY_SPEED * 0.5);

  Serial.println("Homing Y axis...");
  homeAxis('y', XY_SPEED * 0.5);

  Serial.println("Homing Complete. Machine Coordinate System Zeroed.");
  isHomed = true;

  targetX = targetY = targetZ = 0.0;
  currentX = currentY = currentZ = 0.0;

  stepperX.setPinsInverted(DIRECTION_X == -1);
  stepperY.setPinsInverted(DIRECTION_Y == -1);
  stepperZ.setPinsInverted(DIRECTION_Z == -1);
}

// ── loop ─────────────────────────────────────────────────────────
// Must be called once per main-loop iteration.
//   - steppers.run() advances each axis by one step if needed.
//   - currentX/Y/Z are estimated from the remaining distance.
//
// The position estimation uses:
//   current = target - (distanceToGo / steps_per_mm)
// This works because distanceToGo() = (target_steps - current_steps)
// while the motor is moving, and reaches 0 at the target.
void MotionCore::loop() {
  steppers.run();

  currentX = targetX - stepperX.distanceToGo() / STEPS_PER_MM_X;
  currentY = targetY - stepperY.distanceToGo() / STEPS_PER_MM_Y;
  currentZ = targetZ - stepperZ.distanceToGo() / STEPS_PER_MM_Z;
}