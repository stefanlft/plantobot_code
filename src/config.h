#ifndef CONFIG_H
#define CONFIG_H

// --- Workspace Bounds (mm) ---
// Soft limits for the machine coordinate system.
// HOME = zero position after homing, MAX = far end of travel.
// Currently advisory only — not enforced by goTo().
#define HOME_X_POS (0)
#define MAX_X_POS (1000)
#define HOME_Y_POS (0)
#define MAX_Y_POS (1000)
#define HOME_Z_POS (0)
#define MAX_Z_POS (1000)

// --- Acceleration (steps/s^2) ---
// NOTE: MultiStepper uses runSpeed() internally, which does NOT
// apply acceleration profiles.  These values are reserved for
// future non-blocking operation via AccelStepper::run().
#define XY_ACCEL (2000)
#define Z_ACCEL (2000)

// --- Maximum Speed Limits (steps/s) ---
// Caps applied in goTo() so no feedrate request exceeds hardware limits.
#define XY_SPEED (5000)
#define Z_SPEED (5000)

// --- Drive-Train Calibration ---
// MICRO_STEPPING   : driver divisor (1, 2, 4, 8, 16, 32…)
// ROTATION_DISTANCE: linear travel per full motor revolution (mm)
// STEPS_PER_REVOLUTION: full steps per rev (200 for 1.8° stepper)
#define MICRO_STEPPING (16)
#define ROTATION_DISTANCE_X (40)
#define ROTATION_DISTANCE_Y (40)
#define ROTATION_DISTANCE_Z (8)
#define STEPS_PER_REVOLUTION_X (200)
#define STEPS_PER_REVOLUTION_Y (200)
#define STEPS_PER_REVOLUTION_Z (200)

// --- Axis Direction ---
// -1 = motor physically inverted → setPinsInverted(true)
//  1 = normal polarity
// Also multiplied into homing direction in homeAxis().
#define DIRECTION_X (1)
#define DIRECTION_Y (-1)
#define DIRECTION_Z (-1)

// --- Steps-per-mm (compile-time conversion) ---
//   steps_per_rev * microstepping / rotation_distance
// X/Y: 200 * 16 / 40 =  80 steps/mm
// Z:   200 * 16 / 8  = 400 steps/mm
#define STEPS_PER_MM_X                                                         \
  (STEPS_PER_REVOLUTION_X * MICRO_STEPPING / (ROTATION_DISTANCE_X * 1.0))
#define STEPS_PER_MM_Y                                                         \
  (STEPS_PER_REVOLUTION_Y * MICRO_STEPPING / (ROTATION_DISTANCE_Y * 1.0))
#define STEPS_PER_MM_Z                                                         \
  (STEPS_PER_REVOLUTION_Z * MICRO_STEPPING / (ROTATION_DISTANCE_Z * 1.0))

#endif