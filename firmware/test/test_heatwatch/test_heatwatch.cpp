#include <unity.h>
#include "config.h"
#include "heatwatch.h"

void setUp() {}
void tearDown() {}

static const double TARGET = 107.0;
static const double STOP_BELOW = TARGET - WATCH_DOG_TEMP_MARGIN; // 87
static const unsigned long PERIOD = WATCH_DOG_TEMP_PERIOD_MS;

void test_starts_below_margin()
{
  HeatWatch watch = {};
  TEST_ASSERT_FALSE(heatwatch_update(watch, 25.0, TARGET, 1000));
  TEST_ASSERT_TRUE(watch.watching);
  TEST_ASSERT_EQUAL_DOUBLE(25.0 + WATCH_DOG_TEMP_INCREASE, watch.checkpoint);
  TEST_ASSERT_EQUAL(1000 + PERIOD, watch.deadline);
}

void test_does_not_start_near_target()
{
  HeatWatch watch = {};
  // current + increase is not below target - margin
  TEST_ASSERT_FALSE(heatwatch_update(watch, STOP_BELOW - WATCH_DOG_TEMP_INCREASE, TARGET, 0));
  TEST_ASSERT_FALSE(watch.watching);
  TEST_ASSERT_FALSE(heatwatch_update(watch, TARGET, TARGET, 0));
  TEST_ASSERT_FALSE(watch.watching);
}

void test_advances_immediately_on_checkpoint()
{
  HeatWatch watch = {};
  heatwatch_update(watch, 25.0, TARGET, 0);
  // Not yet reached: nothing moves
  TEST_ASSERT_FALSE(heatwatch_update(watch, 27.9, TARGET, 1000));
  TEST_ASSERT_EQUAL_DOUBLE(28.0, watch.checkpoint);
  TEST_ASSERT_EQUAL(PERIOD, watch.deadline);
  // Reached: the next step starts from this reading, with a fresh period
  TEST_ASSERT_FALSE(heatwatch_update(watch, 28.5, TARGET, 2000));
  TEST_ASSERT_TRUE(watch.watching);
  TEST_ASSERT_EQUAL_DOUBLE(28.5 + WATCH_DOG_TEMP_INCREASE, watch.checkpoint);
  TEST_ASSERT_EQUAL(2000 + PERIOD, watch.deadline);
}

void test_stops_when_next_checkpoint_past_margin()
{
  HeatWatch watch = {};
  heatwatch_update(watch, 80.0, TARGET, 0); // checkpoint 83
  TEST_ASSERT_TRUE(watch.watching);
  // 84 reaches the checkpoint, but 84 + 3 is not below 87: stop, no checkpoint past it
  TEST_ASSERT_FALSE(heatwatch_update(watch, 84.0, TARGET, 1000));
  TEST_ASSERT_FALSE(watch.watching);
  // Between the margin and margin + increase it stays off, however long it takes
  TEST_ASSERT_FALSE(heatwatch_update(watch, 84.0, TARGET, 10 * PERIOD));
  TEST_ASSERT_FALSE(watch.watching);
}

void test_stops_entering_margin()
{
  HeatWatch watch = {};
  heatwatch_update(watch, 25.0, TARGET, 0);
  // A jump straight into the margin (or past the checkpoint into it) stops
  TEST_ASSERT_FALSE(heatwatch_update(watch, STOP_BELOW, TARGET, 1000));
  TEST_ASSERT_FALSE(watch.watching);
}

void test_fails_after_period()
{
  HeatWatch watch = {};
  heatwatch_update(watch, 25.0, TARGET, 0);
  TEST_ASSERT_FALSE(heatwatch_update(watch, 27.0, TARGET, PERIOD - 1));
  TEST_ASSERT_TRUE(heatwatch_update(watch, 27.0, TARGET, PERIOD));
}

void test_fails_on_falling_reading()
{
  HeatWatch watch = {};
  heatwatch_update(watch, 60.0, TARGET, 0);
  // A sensor out of its mount: falling toward room temperature
  TEST_ASSERT_FALSE(heatwatch_update(watch, 40.0, TARGET, PERIOD / 2));
  TEST_ASSERT_TRUE(heatwatch_update(watch, 30.0, TARGET, PERIOD));
}

void test_deadline_wraps()
{
  HeatWatch watch = {};
  unsigned long start = (unsigned long)-1000; // just before the clock wraps
  heatwatch_update(watch, 25.0, TARGET, start);
  TEST_ASSERT_FALSE(heatwatch_update(watch, 25.0, TARGET, start + 2000)); // wrapped, period not over
  TEST_ASSERT_TRUE(heatwatch_update(watch, 25.0, TARGET, start + PERIOD));
}

void test_mid_cook_drop_restarts()
{
  HeatWatch watch = {};
  // At target: not watching
  heatwatch_update(watch, TARGET, TARGET, 0);
  TEST_ASSERT_FALSE(watch.watching);
  // A drop to within increase of the margin: still not watching
  heatwatch_update(watch, STOP_BELOW - 1.0, TARGET, 1000);
  TEST_ASSERT_FALSE(watch.watching);
  // A gross drop below it: watching again, and it fails if it does not recover
  TEST_ASSERT_FALSE(heatwatch_update(watch, 70.0, TARGET, 2000));
  TEST_ASSERT_TRUE(watch.watching);
  TEST_ASSERT_EQUAL_DOUBLE(73.0, watch.checkpoint);
  TEST_ASSERT_TRUE(heatwatch_update(watch, 70.0, TARGET, 2000 + PERIOD));
}

void test_same_target_never_extends_deadline()
{
  HeatWatch watch = {};
  heatwatch_update(watch, 25.0, TARGET, 0);
  for (unsigned long now = 500; now < PERIOD; now += 500)
  {
    TEST_ASSERT_FALSE(heatwatch_update(watch, 25.0, TARGET, now));
    TEST_ASSERT_EQUAL(PERIOD, watch.deadline);
  }
  TEST_ASSERT_TRUE(heatwatch_update(watch, 25.0, TARGET, PERIOD));
}

void test_stop()
{
  HeatWatch watch = {};
  heatwatch_update(watch, 25.0, TARGET, 0);
  heatwatch_stop(watch);
  TEST_ASSERT_FALSE(watch.watching);
  // The next reading of a new cook starts a fresh period
  TEST_ASSERT_FALSE(heatwatch_update(watch, 25.0, TARGET, 2 * PERIOD));
  TEST_ASSERT_TRUE(watch.watching);
  TEST_ASSERT_EQUAL(3 * PERIOD, watch.deadline);
}

void test_target_increase_starts_watching()
{
  HeatWatch watch = {};
  heatwatch_update(watch, 60.0, 70.0, 0); // within the margin of 70
  TEST_ASSERT_FALSE(watch.watching);
  heatwatch_update(watch, 60.0, 107.0, 1000);
  TEST_ASSERT_TRUE(watch.watching);
  TEST_ASSERT_EQUAL_DOUBLE(63.0, watch.checkpoint);
  TEST_ASSERT_EQUAL(1000 + PERIOD, watch.deadline);
}

void test_target_increase_keeps_deadline()
{
  HeatWatch watch = {};
  heatwatch_update(watch, 40.0, 100.0, 0);
  // Raising the target while watching does not move the step
  heatwatch_update(watch, 40.0, 130.0, 1000);
  TEST_ASSERT_TRUE(watch.watching);
  TEST_ASSERT_EQUAL_DOUBLE(43.0, watch.checkpoint);
  TEST_ASSERT_EQUAL(PERIOD, watch.deadline);
}

void test_target_decrease_stops_watching()
{
  HeatWatch watch = {};
  heatwatch_update(watch, 50.0, 107.0, 0);
  TEST_ASSERT_TRUE(watch.watching);
  // 60 °C hold: 50 is within its margin
  TEST_ASSERT_FALSE(heatwatch_update(watch, 50.0, 60.0, 1000));
  TEST_ASSERT_FALSE(watch.watching);
}

void test_target_decrease_moves_margin_below_checkpoint()
{
  HeatWatch watch = {};
  heatwatch_update(watch, 60.0, 107.0, 0); // checkpoint 63
  TEST_ASSERT_TRUE(watch.watching);
  // Lowered to 82: 60 is still below the margin (62), but the checkpoint is past it,
  // and a fresh start at 60 wouldn't watch (60 + 3 >= 62): stop
  TEST_ASSERT_FALSE(heatwatch_update(watch, 60.0, 82.0, 1000));
  TEST_ASSERT_FALSE(watch.watching);
  TEST_ASSERT_FALSE(heatwatch_update(watch, 60.0, 82.0, 2 * PERIOD));
  TEST_ASSERT_FALSE(watch.watching);
}

void test_no_temperature_changes_nothing()
{
  HeatWatch watch = {};
  TEST_ASSERT_FALSE(heatwatch_update(watch, NO_TEMPERATURE, TARGET, 0));
  TEST_ASSERT_FALSE(watch.watching);

  heatwatch_update(watch, 25.0, TARGET, 0);
  TEST_ASSERT_FALSE(heatwatch_update(watch, NO_TEMPERATURE, TARGET, 2 * PERIOD));
  TEST_ASSERT_TRUE(watch.watching);
  TEST_ASSERT_EQUAL_DOUBLE(28.0, watch.checkpoint);
  TEST_ASSERT_EQUAL(PERIOD, watch.deadline);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_starts_below_margin);
  RUN_TEST(test_does_not_start_near_target);
  RUN_TEST(test_advances_immediately_on_checkpoint);
  RUN_TEST(test_stops_when_next_checkpoint_past_margin);
  RUN_TEST(test_stops_entering_margin);
  RUN_TEST(test_fails_after_period);
  RUN_TEST(test_fails_on_falling_reading);
  RUN_TEST(test_deadline_wraps);
  RUN_TEST(test_mid_cook_drop_restarts);
  RUN_TEST(test_same_target_never_extends_deadline);
  RUN_TEST(test_stop);
  RUN_TEST(test_target_increase_starts_watching);
  RUN_TEST(test_target_increase_keeps_deadline);
  RUN_TEST(test_target_decrease_stops_watching);
  RUN_TEST(test_target_decrease_moves_margin_below_checkpoint);
  RUN_TEST(test_no_temperature_changes_nothing);
  return UNITY_END();
}
