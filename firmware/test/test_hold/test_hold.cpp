#include <unity.h>
#include "config.h"
#include "hold.h"
#include "status.h"

void setUp() {}
void tearDown() {}

static HoldState active(uint8_t probe, const char *temp)
{
  HoldState hold;
  char probeText[4] = {(char)('0' + probe), '\0'};
  hold_setProbe(hold, probeText);
  hold_setTemp(hold, temp);
  return hold;
}

// A cook at 107.2 with Auto-Hold at 65.6 on probe 1, whose target is 93.3
static status_state cook()
{
  status_state state;
  state.targetTemperature = 107.2;
  state.hold = active(1, "65.6");
  state.probe[0] = 90;
  state.targetProbe[0] = 93.3;
  return state;
}

void test_probe_accepts_1_to_probe_count()
{
  for (int probe = 1; probe <= PROBE_COUNT; probe++)
  {
    HoldState hold;
    char text[4] = {(char)('0' + probe), '\0'};
    TEST_ASSERT_TRUE(hold_setProbe(hold, text));
    TEST_ASSERT_EQUAL(probe, hold.probe);
  }
}

void test_probe_ignores_invalid()
{
  const char *invalid[] = {"5", "-1", "", "1.0", "abc", "255", "257"};
  for (const char *text : invalid)
  {
    HoldState hold = active(2, "65.6");
    TEST_ASSERT_FALSE_MESSAGE(hold_setProbe(hold, text), text);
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

void test_zero_turns_off()
{
  HoldState hold = active(1, "65.6");
  TEST_ASSERT_FALSE(hold_setProbe(hold, "0"));
  TEST_ASSERT_EQUAL(0, hold.probe);
  TEST_ASSERT_EQUAL_DOUBLE(0, hold.temp);
  TEST_ASSERT_FALSE(hold.triggered);

  hold = active(1, "65.6");
  hold.triggered = true;
  TEST_ASSERT_FALSE(hold_setTemp(hold, "0.0"));
  TEST_ASSERT_EQUAL(0, hold.probe);
  TEST_ASSERT_EQUAL_DOUBLE(0, hold.temp);
  TEST_ASSERT_FALSE(hold.triggered);
}

void test_is_active()
{
  HoldState hold;
  TEST_ASSERT_FALSE(hold_isActive(hold));
  hold_setProbe(hold, "3");
  TEST_ASSERT_FALSE(hold_isActive(hold)); // no temperature yet
  hold_setTemp(hold, "65.6");
  TEST_ASSERT_TRUE(hold_isActive(hold));
  hold.triggered = true;
  TEST_ASSERT_TRUE(hold_isActive(hold)); // still active while holding

  hold = HoldState();
  hold_setTemp(hold, "65.6");
  TEST_ASSERT_FALSE(hold_isActive(hold)); // no probe yet
}

// A state not set through hold_setTemp() (a resume) outside the range is not active
void test_not_active_out_of_range()
{
  HoldState hold = active(1, "65.6");
  hold.temp = MAX_TEMP + 0.1;
  TEST_ASSERT_FALSE(hold_isActive(hold));
  hold.temp = HOLD_MIN_TEMP - 0.1;
  TEST_ASSERT_FALSE(hold_isActive(hold));
}

void test_is_triggered()
{
  HoldState hold = active(1, "65.6");
  TEST_ASSERT_FALSE(hold_isTriggered(hold));
  hold.triggered = true;
  TEST_ASSERT_TRUE(hold_isTriggered(hold));
}

void test_clear()
{
  HoldState hold = active(2, "65.6");
  hold.triggered = true;
  hold_clear(hold);
  TEST_ASSERT_EQUAL(0, hold.probe);
  TEST_ASSERT_EQUAL_DOUBLE(0, hold.temp);
  TEST_ASSERT_FALSE(hold_isTriggered(hold));
  TEST_ASSERT_FALSE(hold_isActive(hold));
}

void test_loop_triggers_above_target()
{
  status_state state = cook();
  state.probe[0] = 93.4;
  TEST_ASSERT_TRUE(hold_loop(&state));
  TEST_ASSERT_TRUE(hold_isTriggered(state.hold));
  TEST_ASSERT_EQUAL_DOUBLE(65.6, state.targetTemperature);
}

void test_loop_no_trigger_at_or_below_target()
{
  status_state state = cook();
  TEST_ASSERT_FALSE(hold_loop(&state));
  state.probe[0] = 93.3;
  TEST_ASSERT_FALSE(hold_loop(&state));
  TEST_ASSERT_FALSE(hold_isTriggered(state.hold));
  TEST_ASSERT_EQUAL_DOUBLE(107.2, state.targetTemperature);
}

void test_loop_no_trigger_unplugged()
{
  status_state state = cook();
  state.probe[0] = NO_TEMPERATURE;
  TEST_ASSERT_FALSE(hold_loop(&state));
  TEST_ASSERT_FALSE(hold_isTriggered(state.hold));
}

void test_loop_no_trigger_without_probe_target()
{
  status_state state = cook();
  state.targetProbe[0] = 0;
  TEST_ASSERT_FALSE(hold_loop(&state));
  TEST_ASSERT_FALSE(hold_isTriggered(state.hold));
}

void test_loop_other_probe_does_not_trigger()
{
  status_state state = cook();
  state.probe[1] = 95;
  state.targetProbe[1] = 93.3;
  TEST_ASSERT_FALSE(hold_loop(&state));
}

void test_loop_no_trigger_when_already_triggered()
{
  status_state state = cook();
  state.probe[0] = 93.4;
  state.hold.triggered = true;
  state.targetTemperature = 70; // holdTemp moved while holding stays put
  TEST_ASSERT_FALSE(hold_loop(&state));
  TEST_ASSERT_EQUAL_DOUBLE(70, state.targetTemperature);
}

void test_loop_no_trigger_without_cook()
{
  status_state state = cook();
  state.probe[0] = 93.4;
  state.targetTemperature = 0;
  TEST_ASSERT_FALSE(hold_loop(&state));
  TEST_ASSERT_FALSE(hold_isTriggered(state.hold));
  TEST_ASSERT_EQUAL_DOUBLE(0, state.targetTemperature);
}

void test_loop_no_trigger_when_aborted()
{
  status_state state = cook();
  state.probe[0] = 93.4;
  state.abort.active = true;
  TEST_ASSERT_FALSE(hold_loop(&state));
  TEST_ASSERT_FALSE(hold_isTriggered(state.hold));
}

void test_loop_no_trigger_when_not_active()
{
  status_state state = cook();
  state.probe[0] = 93.4;
  state.hold = HoldState();
  TEST_ASSERT_FALSE(hold_loop(&state));
  hold_setProbe(state.hold, "1"); // probe only
  TEST_ASSERT_FALSE(hold_loop(&state));
  TEST_ASSERT_EQUAL_DOUBLE(107.2, state.targetTemperature);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_probe_accepts_1_to_probe_count);
  RUN_TEST(test_probe_ignores_invalid);
  RUN_TEST(test_temp_range);
  RUN_TEST(test_zero_turns_off);
  RUN_TEST(test_is_active);
  RUN_TEST(test_not_active_out_of_range);
  RUN_TEST(test_is_triggered);
  RUN_TEST(test_clear);
  RUN_TEST(test_loop_triggers_above_target);
  RUN_TEST(test_loop_no_trigger_at_or_below_target);
  RUN_TEST(test_loop_no_trigger_unplugged);
  RUN_TEST(test_loop_no_trigger_without_probe_target);
  RUN_TEST(test_loop_other_probe_does_not_trigger);
  RUN_TEST(test_loop_no_trigger_when_already_triggered);
  RUN_TEST(test_loop_no_trigger_without_cook);
  RUN_TEST(test_loop_no_trigger_when_aborted);
  RUN_TEST(test_loop_no_trigger_when_not_active);
  return UNITY_END();
}
