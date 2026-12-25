#include <unity.h>
#include "probetargets.h"

void setUp() {}
void tearDown() {}

void test_no_targets_never_reached()
{
  double targets[4] = {0, 0, 0, 0};
  bool atTarget[4] = {true, true, true, true};
  TEST_ASSERT_FALSE(probeTargets_allReached(targets, atTarget, 4));
}

void test_one_target()
{
  double targets[4] = {0, 93.3, 0, 0};
  bool atTarget[4] = {false, false, false, false};
  TEST_ASSERT_FALSE(probeTargets_allReached(targets, atTarget, 4));
  atTarget[1] = true;
  TEST_ASSERT_TRUE(probeTargets_allReached(targets, atTarget, 4));
}

void test_two_targets_need_both()
{
  double targets[4] = {93.3, 0, 71.1, 0};
  bool atTarget[4] = {true, false, false, false};
  TEST_ASSERT_FALSE(probeTargets_allReached(targets, atTarget, 4));
  atTarget[2] = true;
  TEST_ASSERT_TRUE(probeTargets_allReached(targets, atTarget, 4));
}

void test_probe_without_target_ignored()
{
  double targets[4] = {93.3, 0, 0, 0};
  bool atTarget[4] = {true, false, false, false};
  TEST_ASSERT_TRUE(probeTargets_allReached(targets, atTarget, 4));
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_no_targets_never_reached);
  RUN_TEST(test_one_target);
  RUN_TEST(test_two_targets_need_both);
  RUN_TEST(test_probe_without_target_ignored);
  return UNITY_END();
}
