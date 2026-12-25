#include <unity.h>
#include "config.h"
#include "hold.h"
#include "heatwatch.h"

void setUp() {}
void tearDown() {}

static HoldState armed(uint8_t probe, const char *temp)
{
  HoldState hold;
  char probeText[4] = {(char)('0' + probe), '\0'};
  hold_setProbe(hold, probeText);
  hold_setTemp(hold, temp);
  return hold;
}

void test_probe_accepts_1_to_probe_count()
{
  for (int probe = 1; probe <= PROBE_COUNT; probe++)
  {
    HoldState hold;
    char text[4] = {(char)('0' + probe), '\0'};
    hold_setProbe(hold, text);
    TEST_ASSERT_EQUAL(probe, hold.probe);
  }
}

void test_probe_ignores_invalid()
{
  const char *invalid[] = {"5", "-1", "", "1.0", "abc", "255", "257"};
  for (const char *text : invalid)
  {
    HoldState hold = armed(2, "65.6");
    hold_setProbe(hold, text);
    TEST_ASSERT_EQUAL_MESSAGE(2, hold.probe, text);
    TEST_ASSERT_EQUAL_DOUBLE_MESSAGE(65.6, hold.temp, text);
  }
}

void test_temp_range()
{
  HoldState hold;
  TEST_ASSERT_TRUE(hold_setTemp(hold, "60"));
  TEST_ASSERT_EQUAL_DOUBLE(HOLD_MIN_TEMP, hold.temp);
  TEST_ASSERT_TRUE(hold_setTemp(hold, "135.0"));
  TEST_ASSERT_EQUAL_DOUBLE(MAX_TEMP, hold.temp);
  TEST_ASSERT_TRUE(hold_setTemp(hold, "65.6"));
  TEST_ASSERT_EQUAL_DOUBLE(65.6, hold.temp);

  const char *invalid[] = {"59.9", "135.1", "-60", "65.55", "abc", "", "1e2"};
  for (const char *text : invalid)
  {
    TEST_ASSERT_FALSE_MESSAGE(hold_setTemp(hold, text), text);
    TEST_ASSERT_EQUAL_DOUBLE_MESSAGE(65.6, hold.temp, text);
  }
}

void test_zero_disarms()
{
  HoldState hold = armed(1, "65.6");
  hold_setProbe(hold, "0");
  TEST_ASSERT_EQUAL(0, hold.probe);
  TEST_ASSERT_EQUAL_DOUBLE(0, hold.temp);
  TEST_ASSERT_FALSE(hold.active);

  hold = armed(1, "65.6");
  hold.active = true;
  TEST_ASSERT_FALSE(hold_setTemp(hold, "0.0"));
  TEST_ASSERT_EQUAL(0, hold.probe);
  TEST_ASSERT_EQUAL_DOUBLE(0, hold.temp);
  TEST_ASSERT_FALSE(hold.active);
}

void test_arm()
{
  HoldState hold;
  TEST_ASSERT_FALSE(hold_isArmed(hold));
  hold_setProbe(hold, "3");
  TEST_ASSERT_FALSE(hold_isArmed(hold)); // no temperature yet
  hold_setTemp(hold, "65.6");
  TEST_ASSERT_TRUE(hold_isArmed(hold));

  hold = HoldState();
  hold_setTemp(hold, "65.6");
  TEST_ASSERT_FALSE(hold_isArmed(hold)); // no probe yet
}

// A state not set through hold_setTemp() (a resume) outside the range is not armed
void test_not_armed_out_of_range()
{
  HoldState hold = armed(1, "65.6");
  hold.temp = MAX_TEMP + 0.1;
  TEST_ASSERT_FALSE(hold_isArmed(hold));
  TEST_ASSERT_FALSE(hold_shouldTrigger(hold, true));
  hold.temp = HOLD_MIN_TEMP - 0.1;
  TEST_ASSERT_FALSE(hold_isArmed(hold));
}

void test_trigger()
{
  HoldState hold = armed(1, "65.6");
  TEST_ASSERT_TRUE(hold_shouldTrigger(hold, true));
  TEST_ASSERT_FALSE(hold_shouldTrigger(hold, false));

  // once active it doesn't trigger again, also after a new probe
  hold.active = true;
  TEST_ASSERT_FALSE(hold_isArmed(hold));
  TEST_ASSERT_FALSE(hold_shouldTrigger(hold, true));
  hold_setProbe(hold, "2");
  TEST_ASSERT_EQUAL(2, hold.probe);
  TEST_ASSERT_TRUE(hold.active);
  TEST_ASSERT_FALSE(hold_shouldTrigger(hold, true));
}

// The caller passes the probe alarm: false while the probe is unplugged or has
// no target, so those never trigger.
void test_no_trigger_when_not_armed()
{
  HoldState hold;
  TEST_ASSERT_FALSE(hold_shouldTrigger(hold, true));
  hold_setProbe(hold, "1");
  TEST_ASSERT_FALSE(hold_shouldTrigger(hold, true));
}

void test_manual_target_while_armed_keeps_hold()
{
  HoldState hold = armed(4, "70");
  hold_clearIfActive(hold);
  TEST_ASSERT_TRUE(hold_isArmed(hold));
  TEST_ASSERT_EQUAL(4, hold.probe);
  TEST_ASSERT_EQUAL_DOUBLE(70, hold.temp);
}

void test_manual_target_while_active_clears_hold()
{
  HoldState hold = armed(4, "70");
  hold.active = true;
  hold_clearIfActive(hold);
  TEST_ASSERT_EQUAL(0, hold.probe);
  TEST_ASSERT_EQUAL_DOUBLE(0, hold.temp);
  TEST_ASSERT_FALSE(hold.active);
}

void test_clear()
{
  HoldState hold = armed(2, "65.6");
  hold.active = true;
  hold_clear(hold);
  TEST_ASSERT_EQUAL(0, hold.probe);
  TEST_ASSERT_EQUAL_DOUBLE(0, hold.temp);
  TEST_ASSERT_FALSE(hold.active);
  TEST_ASSERT_FALSE(hold_isArmed(hold));
}

// 65.6 + HOLD_COAST_EXIT_MARGIN
static const double COAST_EXIT = 65.6 + HOLD_COAST_EXIT_MARGIN;

void test_trigger_above_margin_coasts()
{
  HoldState hold = armed(1, "65.6");
  hold_trigger(hold, COAST_EXIT + 0.1);
  TEST_ASSERT_TRUE(hold.active);
  TEST_ASSERT_TRUE(hold.coasting);
  TEST_ASSERT_EQUAL_DOUBLE(HOLD_COAST_FLOOR_TEMP, hold_target(hold));
  TEST_ASSERT_FALSE(hold_shouldTrigger(hold, true));
}

void test_trigger_at_margin_holds()
{
  HoldState hold = armed(1, "65.6");
  hold_trigger(hold, COAST_EXIT);
  TEST_ASSERT_TRUE(hold.active);
  TEST_ASSERT_FALSE(hold.coasting);
  TEST_ASSERT_EQUAL_DOUBLE(65.6, hold_target(hold));
}

void test_coast_ends_when_probe_drops()
{
  HoldState hold = armed(1, "65.6");
  hold_trigger(hold, 95.0);
  hold_updateCoast(hold, COAST_EXIT + 0.1);
  TEST_ASSERT_TRUE(hold.coasting);
  hold_updateCoast(hold, COAST_EXIT);
  TEST_ASSERT_TRUE(hold.active);
  TEST_ASSERT_FALSE(hold.coasting);
  TEST_ASSERT_EQUAL_DOUBLE(65.6, hold_target(hold));

  // holding never coasts again
  hold_updateCoast(hold, 95.0);
  TEST_ASSERT_FALSE(hold.coasting);
}

// Fail safe: an unplugged probe never leaves the meat cooling unwatched
void test_coast_ends_when_probe_unplugged()
{
  HoldState hold = armed(1, "65.6");
  hold_trigger(hold, 95.0);
  hold_updateCoast(hold, NO_TEMPERATURE);
  TEST_ASSERT_TRUE(hold.active);
  TEST_ASSERT_FALSE(hold.coasting);
  TEST_ASSERT_EQUAL_DOUBLE(65.6, hold_target(hold));
}

// main.cpp's setHoldTemp(): a new temperature, then hold_updateCoast() with the probe
void test_hold_temp_while_coasting()
{
  HoldState hold = armed(1, "65.6");
  hold_trigger(hold, 85.0);

  // 85 is still above 70 + margin: keeps coasting
  TEST_ASSERT_TRUE(hold_setTemp(hold, "70"));
  hold_updateCoast(hold, 85.0);
  TEST_ASSERT_TRUE(hold.coasting);
  TEST_ASSERT_EQUAL_DOUBLE(HOLD_COAST_FLOOR_TEMP, hold_target(hold));

  // 85 is not above 76.7 + margin: holds at once
  TEST_ASSERT_TRUE(hold_setTemp(hold, "76.7"));
  hold_updateCoast(hold, 85.0);
  TEST_ASSERT_TRUE(hold.active);
  TEST_ASSERT_FALSE(hold.coasting);
  TEST_ASSERT_EQUAL_DOUBLE(76.7, hold_target(hold));
}

void test_manual_target_while_coasting_clears_hold()
{
  HoldState hold = armed(1, "65.6");
  hold_trigger(hold, 95.0);
  hold_clearIfActive(hold);
  TEST_ASSERT_FALSE(hold.active);
  TEST_ASSERT_FALSE(hold.coasting);
  TEST_ASSERT_EQUAL(0, hold.probe);
}

// endCook() and an abort use hold_clear()
void test_clear_while_coasting()
{
  HoldState hold = armed(1, "65.6");
  hold_trigger(hold, 95.0);
  hold_clear(hold);
  TEST_ASSERT_FALSE(hold.active);
  TEST_ASSERT_FALSE(hold.coasting);
  TEST_ASSERT_EQUAL(0, hold.probe);
  TEST_ASSERT_EQUAL_DOUBLE(0, hold.temp);
}

// main.cpp's setHoldProbe() and setHoldTemp(): the target is taken before the hold is turned off
void test_turn_off_while_coasting_keeps_hold_temp()
{
  HoldState hold = armed(1, "65.6");
  hold_trigger(hold, 95.0);
  double target = hold_targetAfterTurnOff(hold, hold_target(hold));
  hold_setProbe(hold, "0");
  TEST_ASSERT_FALSE(hold.active);
  TEST_ASSERT_EQUAL_DOUBLE(65.6, target);

  hold = armed(1, "65.6");
  hold_trigger(hold, 95.0);
  target = hold_targetAfterTurnOff(hold, hold_target(hold));
  TEST_ASSERT_FALSE(hold_setTemp(hold, "0"));
  TEST_ASSERT_EQUAL(0, hold.probe);
  TEST_ASSERT_EQUAL_DOUBLE(65.6, target);
}

// Holding or only armed: the cabinet target stays as it is
void test_turn_off_not_coasting_keeps_target()
{
  HoldState hold = armed(1, "65.6");
  TEST_ASSERT_EQUAL_DOUBLE(107.2, hold_targetAfterTurnOff(hold, 107.2));
  hold_trigger(hold, 70.0);
  TEST_ASSERT_EQUAL_DOUBLE(65.6, hold_targetAfterTurnOff(hold, hold_target(hold)));
}

// The heat-up watch needs nothing for the coast: idle while the cabinet cools
// above HOLD_COAST_FLOOR_TEMP, and it starts on its own when the coast ends with
// the cabinet far below the hold temperature.
void test_heat_watch_through_coast()
{
  HoldState hold = armed(1, "65.6");
  HeatWatch watch;
  hold_trigger(hold, 95.0);
  for (double cabinet = 107.0; cabinet > HOLD_COAST_FLOOR_TEMP; cabinet -= 1.0)
  {
    TEST_ASSERT_FALSE(heatwatch_update(watch, cabinet, hold_target(hold), 0));
    TEST_ASSERT_FALSE(watch.watching);
  }
  hold_updateCoast(hold, COAST_EXIT);
  TEST_ASSERT_FALSE(heatwatch_update(watch, 40.0, hold_target(hold), 0));
  TEST_ASSERT_TRUE(watch.watching);
}

void test_is_on_armed_or_active()
{
  HoldState hold = armed(1, "65.6");
  TEST_ASSERT_TRUE(hold_isOn(hold));
  hold_trigger(hold, 95.0); // coasting
  TEST_ASSERT_TRUE(hold_isOn(hold));
  hold_updateCoast(hold, 70.0); // holding
  TEST_ASSERT_TRUE(hold_isOn(hold));
  hold_setProbe(hold, "0");
  TEST_ASSERT_FALSE(hold_isOn(hold));
  HoldState probeOnly;
  hold_setProbe(probeOnly, "1");
  TEST_ASSERT_FALSE(hold_isOn(probeOnly));
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_probe_accepts_1_to_probe_count);
  RUN_TEST(test_probe_ignores_invalid);
  RUN_TEST(test_temp_range);
  RUN_TEST(test_zero_disarms);
  RUN_TEST(test_arm);
  RUN_TEST(test_not_armed_out_of_range);
  RUN_TEST(test_trigger);
  RUN_TEST(test_no_trigger_when_not_armed);
  RUN_TEST(test_manual_target_while_armed_keeps_hold);
  RUN_TEST(test_manual_target_while_active_clears_hold);
  RUN_TEST(test_clear);
  RUN_TEST(test_trigger_above_margin_coasts);
  RUN_TEST(test_trigger_at_margin_holds);
  RUN_TEST(test_coast_ends_when_probe_drops);
  RUN_TEST(test_coast_ends_when_probe_unplugged);
  RUN_TEST(test_hold_temp_while_coasting);
  RUN_TEST(test_manual_target_while_coasting_clears_hold);
  RUN_TEST(test_clear_while_coasting);
  RUN_TEST(test_heat_watch_through_coast);
  RUN_TEST(test_turn_off_while_coasting_keeps_hold_temp);
  RUN_TEST(test_turn_off_not_coasting_keeps_target);
  RUN_TEST(test_is_on_armed_or_active);
  return UNITY_END();
}
