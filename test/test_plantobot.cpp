#include "unity.h"

// ── Mock state globals (defined once, used by all tests) ──────
int mock_lastPinMode_pin = -1;
int mock_lastPinMode_mode = -1;
int mock_lastDigitalWrite_pin = -1;
int mock_lastDigitalWrite_val = -1;
int mock_lastDigitalRead_pin = -1;
int mock_digitalRead_return = 1;
unsigned long mock_millis_return = 0;

#include "config.h"
#include "movement.hpp"
#include "parser.hpp"
#include "pins.h"

// ── Helpers ────────────────────────────────────────────────────
static void drain(MotionCore &m) {
  for (int i = 0; i < 20000; i++) {
    m.loop();
    if (m.isStationary())
      break;
  }
}

static void home(MotionCore &m) {
  mock_digitalRead_return = LOW;
  mock_millis_return = 0;
  m.homeSequence();
}

void setUp(void) {
  mock_lastPinMode_pin = -1;
  mock_lastPinMode_mode = -1;
  mock_lastDigitalWrite_pin = -1;
  mock_lastDigitalWrite_val = -1;
  mock_lastDigitalRead_pin = -1;
  mock_digitalRead_return = HIGH;
  mock_millis_return = 0;
}

void tearDown(void) {}

// ═══════════════════════════════════════════════════════════════
//  CONFIG TESTS
// ═══════════════════════════════════════════════════════════════

static void cfg_StepsPerMm_X(void) {
  TEST_ASSERT_EQUAL_INT(80, (int)STEPS_PER_MM_X);
}

static void cfg_StepsPerMm_Y(void) {
  TEST_ASSERT_EQUAL_INT(80, (int)STEPS_PER_MM_Y);
}

static void cfg_StepsPerMm_Z(void) {
  TEST_ASSERT_EQUAL_INT(400, (int)STEPS_PER_MM_Z);
}

static void cfg_SpeedsPositive(void) {
  TEST_ASSERT_TRUE(XY_SPEED > 0);
  TEST_ASSERT_TRUE(Z_SPEED > 0);
}

static void cfg_AccelerationsPositive(void) {
  TEST_ASSERT_TRUE(XY_ACCEL > 0);
  TEST_ASSERT_TRUE(Z_ACCEL > 0);
}

static void cfg_WorkspaceBounds(void) {
  TEST_ASSERT_TRUE(MAX_X_POS > HOME_X_POS);
  TEST_ASSERT_TRUE(MAX_Y_POS > HOME_Y_POS);
  TEST_ASSERT_TRUE(MAX_Z_POS > HOME_Z_POS);
}

static void cfg_DirectionSign(void) {
  TEST_ASSERT_TRUE(DIRECTION_X == -1 || DIRECTION_X == 1);
  TEST_ASSERT_TRUE(DIRECTION_Y == -1 || DIRECTION_Y == 1);
  TEST_ASSERT_TRUE(DIRECTION_Z == -1 || DIRECTION_Z == 1);
}

// ═══════════════════════════════════════════════════════════════
//  MOTION TESTS
// ═══════════════════════════════════════════════════════════════

static void mot_ConstructorEnablesMotors(void) {
  MotionCore m;
  TEST_ASSERT_EQUAL_INT(ENABLE, mock_lastDigitalWrite_pin);
  TEST_ASSERT_EQUAL_INT(LOW, mock_lastDigitalWrite_val);
}

static void mot_InitiallyStationary(void) {
  MotionCore m;
  TEST_ASSERT_TRUE(m.isStationary());
}

static void mot_HomeLeavesStationary(void) {
  MotionCore m;
  home(m);
  TEST_ASSERT_TRUE(m.isStationary());
}

static void mot_EnableMotors(void) {
  MotionCore m;
  mock_lastDigitalWrite_pin = -1;
  m.enableMotors(true);
  TEST_ASSERT_EQUAL_INT(ENABLE, mock_lastDigitalWrite_pin);
  TEST_ASSERT_EQUAL_INT(LOW, mock_lastDigitalWrite_val);
}

static void mot_DisableMotors(void) {
  MotionCore m;
  m.enableMotors(false);
  TEST_ASSERT_EQUAL_INT(ENABLE, mock_lastDigitalWrite_pin);
  TEST_ASSERT_EQUAL_INT(HIGH, mock_lastDigitalWrite_val);
}

static void mot_GoToReturnsFalseBeforeHoming(void) {
  MotionCore m;
  TEST_ASSERT_FALSE(m.goTo(100, 100, 10, 500));
  TEST_ASSERT_TRUE(m.isStationary());
}

static void mot_GoToReturnsTrueAfterHoming(void) {
  MotionCore m;
  home(m);
  TEST_ASSERT_TRUE(m.goTo(10, 10, 1, 500));
}

static void mot_GoToNegativeFeedrateUsesDefaults(void) {
  MotionCore m;
  home(m);
  TEST_ASSERT_TRUE(m.goTo(100, 100, 10, -1.0));
  TEST_ASSERT_FALSE(m.isStationary());
}

static void mot_LoopAdvancesPosition(void) {
  MotionCore m;
  home(m);
  m.goTo(100, 100, 10, 500);
  TEST_ASSERT_FALSE(m.isStationary());
  for (int i = 0; i < 50; i++)
    m.loop();
  TEST_ASSERT(m.getX() > 0.0);
  TEST_ASSERT(m.getY() > 0.0);
  TEST_ASSERT(m.getZ() > 0.0);
}

static void mot_LoopCompletesFullMove(void) {
  MotionCore m;
  home(m);
  m.goTo(100, 100, 10, 500);
  drain(m);
  TEST_ASSERT_TRUE(m.isStationary());
  TEST_ASSERT_FLOAT_WITHIN(0.5, 100.0, m.getX());
  TEST_ASSERT_FLOAT_WITHIN(0.5, 100.0, m.getY());
  TEST_ASSERT_FLOAT_WITHIN(0.5, 10.0, m.getZ());
  TEST_ASSERT_EQUAL_FLOAT(100.0, m.getX());
  TEST_ASSERT_EQUAL_FLOAT(100.0, m.getY());
  TEST_ASSERT_EQUAL_FLOAT(10.0, m.getZ());
}

// ═══════════════════════════════════════════════════════════════
//  PARSER TESTS
// ═══════════════════════════════════════════════════════════════

static void par_G0_MovesToCoordinates(void) {
  MotionCore m;
  home(m);
  GCodeParser p(m);
  TEST_ASSERT_TRUE(p.processLine("G0 X10 Y20 Z30"));
  drain(m);
  TEST_ASSERT_TRUE(m.isStationary());
  TEST_ASSERT_FLOAT_WITHIN(0.5, 10.0, m.getX());
  TEST_ASSERT_FLOAT_WITHIN(0.5, 20.0, m.getY());
  TEST_ASSERT_FLOAT_WITHIN(0.5, 30.0, m.getZ());
}

static void par_G0_PartialCoordinates(void) {
  MotionCore m;
  home(m);
  GCodeParser p(m);
  p.processLine("G1 X50 Y50 F1000");
  drain(m);
  p.processLine("G0 X10");
  drain(m);
  TEST_ASSERT_FLOAT_WITHIN(0.5, 10.0, m.getX());
  TEST_ASSERT_FLOAT_WITHIN(0.5, 50.0, m.getY());
}

static void par_G1_MovesAtFeedrate(void) {
  MotionCore m;
  home(m);
  GCodeParser p(m);
  TEST_ASSERT_TRUE(p.processLine("G1 X100 Y100 Z10 F1000"));
  drain(m);
  TEST_ASSERT_TRUE(m.isStationary());
  TEST_ASSERT_FLOAT_WITHIN(0.5, 100.0, m.getX());
  TEST_ASSERT_FLOAT_WITHIN(0.5, 100.0, m.getY());
  TEST_ASSERT_FLOAT_WITHIN(0.5, 10.0, m.getZ());
}

static void par_G1_RemembersFeedrate(void) {
  MotionCore m;
  home(m);
  GCodeParser p(m);
  p.processLine("G1 X10 F500");
  drain(m);
  TEST_ASSERT_FLOAT_WITHIN(0.5, 10.0, m.getX());
  p.processLine("G1 Y20");
  drain(m);
  TEST_ASSERT_FLOAT_WITHIN(0.5, 20.0, m.getY());
}

static void par_G28_HomesMachine(void) {
  MotionCore m;
  home(m);
  GCodeParser p(m);
  p.processLine("G1 X50 F1000");
  drain(m);
  TEST_ASSERT(m.getX() > 1.0);

  mock_digitalRead_return = LOW;
  mock_millis_return = 0;
  TEST_ASSERT_TRUE(p.processLine("G28"));
  drain(m);
  TEST_ASSERT_EQUAL_FLOAT(0.0, m.getX());
  TEST_ASSERT_EQUAL_FLOAT(0.0, m.getY());
  TEST_ASSERT_EQUAL_FLOAT(0.0, m.getZ());
}

static void par_M17_EnablesMotors(void) {
  MotionCore m;
  GCodeParser p(m);
  mock_lastDigitalWrite_pin = -1;
  p.processLine("M17");
  TEST_ASSERT_EQUAL_INT(ENABLE, mock_lastDigitalWrite_pin);
  TEST_ASSERT_EQUAL_INT(LOW, mock_lastDigitalWrite_val);
}

static void par_M18_DisablesMotors(void) {
  MotionCore m;
  GCodeParser p(m);
  mock_lastDigitalWrite_pin = -1;
  p.processLine("M18");
  TEST_ASSERT_EQUAL_INT(ENABLE, mock_lastDigitalWrite_pin);
  TEST_ASSERT_EQUAL_INT(HIGH, mock_lastDigitalWrite_val);
}

static void par_UnknownGCodeReturnsFalse(void) {
  MotionCore m;
  GCodeParser p(m);
  TEST_ASSERT_FALSE(p.processLine("G99"));
}

static void par_UnknownMCodeReturnsFalse(void) {
  MotionCore m;
  GCodeParser p(m);
  TEST_ASSERT_FALSE(p.processLine("M99"));
}

static void par_EmptyLineReturnsFalse(void) {
  MotionCore m;
  GCodeParser p(m);
  TEST_ASSERT_FALSE(p.processLine(""));
  TEST_ASSERT_FALSE(p.processLine("   "));
}

static void par_CommentAfterSemicolonIgnored(void) {
  MotionCore m;
  home(m);
  GCodeParser p(m);
  p.processLine("G0 X10 Y20 ; this is a comment");
  drain(m);
  TEST_ASSERT_FLOAT_WITHIN(0.5, 10.0, m.getX());
}

static void par_LineNumberHandled(void) {
  MotionCore m;
  home(m);
  GCodeParser p(m);
  p.processLine("N0010 G1 X10 F1000");
  drain(m);
  TEST_ASSERT_FLOAT_WITHIN(0.5, 10.0, m.getX());
}

static void par_CaseInsensitive(void) {
  MotionCore m;
  home(m);
  GCodeParser p(m);
  p.processLine("g1 x25 y35 f500");
  drain(m);
  TEST_ASSERT_FLOAT_WITHIN(0.5, 25.0, m.getX());
  TEST_ASSERT_FLOAT_WITHIN(0.5, 35.0, m.getY());
}

// ═══════════════════════════════════════════════════════════════
//  MAIN
// ═══════════════════════════════════════════════════════════════

int main(void) {
  UNITY_BEGIN();

  // Config
  RUN_TEST(cfg_StepsPerMm_X);
  RUN_TEST(cfg_StepsPerMm_Y);
  RUN_TEST(cfg_StepsPerMm_Z);
  RUN_TEST(cfg_SpeedsPositive);
  RUN_TEST(cfg_AccelerationsPositive);
  RUN_TEST(cfg_WorkspaceBounds);
  RUN_TEST(cfg_DirectionSign);

  // Motion
  RUN_TEST(mot_ConstructorEnablesMotors);
  RUN_TEST(mot_InitiallyStationary);
  RUN_TEST(mot_HomeLeavesStationary);
  RUN_TEST(mot_EnableMotors);
  RUN_TEST(mot_DisableMotors);
  RUN_TEST(mot_GoToReturnsFalseBeforeHoming);
  RUN_TEST(mot_GoToReturnsTrueAfterHoming);
  RUN_TEST(mot_GoToNegativeFeedrateUsesDefaults);
  RUN_TEST(mot_LoopAdvancesPosition);
  RUN_TEST(mot_LoopCompletesFullMove);

  // Parser
  RUN_TEST(par_G0_MovesToCoordinates);
  RUN_TEST(par_G0_PartialCoordinates);
  RUN_TEST(par_G1_MovesAtFeedrate);
  RUN_TEST(par_G1_RemembersFeedrate);
  RUN_TEST(par_G28_HomesMachine);
  RUN_TEST(par_M17_EnablesMotors);
  RUN_TEST(par_M18_DisablesMotors);
  RUN_TEST(par_UnknownGCodeReturnsFalse);
  RUN_TEST(par_UnknownMCodeReturnsFalse);
  RUN_TEST(par_EmptyLineReturnsFalse);
  RUN_TEST(par_CommentAfterSemicolonIgnored);
  RUN_TEST(par_LineNumberHandled);
  RUN_TEST(par_CaseInsensitive);

  return UNITY_END();
}
