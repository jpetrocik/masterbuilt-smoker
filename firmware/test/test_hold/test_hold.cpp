#include <unity.h>
#include "config.h"
#include "hold.h"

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

void test_is_on_armed_or_active()
{
  HoldState hold = armed(1, "65.6");
  TEST_ASSERT_TRUE(hold_isOn(hold));
  hold.active = true;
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
  RUN_TEST(test_is_on_armed_or_active);
  return UNITY_END();
}
