#ifndef PINS_H
#define PINS_H

// --- Stepper Motor Control Pins (DRIVER interface: STEP + DIR) ---
// Each axis uses two pins: one for the step pulse, one for direction.
// AccelStepper::DRIVER mode generates a rising-edge step pulse on the
// STEP pin and sets the DIR pin HIGH or LOW before each step.
#define PIN_X_STEP (2)
#define PIN_X_DIR (5)

#define PIN_Y_STEP (12)
#define PIN_Y_DIR (13)

#define PIN_Z_STEP (4)
#define PIN_Z_DIR (7)

// --- Endstop Limit Switch Pins (INPUT_PULLUP, active LOW) ---
// Switches connect the pin to GND when triggered.  The internal pull-up
// resistor holds the pin HIGH when the switch is open (untriggered).
// digitalRead() returns LOW when the endstop is pressed.
#define PIN_X_STOP (9)
#define PIN_Y_STOP (10)
#define PIN_Z_STOP (11)

// --- Humidity Sensor (analog input) ---
#define PIN_HUMIDITY A5

// --- Global Stepper Driver Enable Pin (active LOW) ---
// LOW  = drivers enabled (motors hold torque)
// HIGH = drivers disabled (motors freewheel, save power)
#define ENABLE 8

#endif