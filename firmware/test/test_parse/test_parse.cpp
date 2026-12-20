#include <math.h>
#include <stdio.h>
#include <unity.h>
#include "config.h"
#include "parse.h"

void setUp() {}
void tearDown() {}

static void assertTenths(const char *text, long expected)
{
  long tenths = 0;
  TEST_ASSERT_TRUE_MESSAGE(parse_tenths(text, tenths), text);
  TEST_ASSERT_EQUAL_MESSAGE(expected, tenths, text);
}

static void assertNotTenths(const char *text)
{
  long tenths = 1234;
  TEST_ASSERT_FALSE_MESSAGE(parse_tenths(text, tenths), text);
  TEST_ASSERT_EQUAL_MESSAGE(1234, tenths, text);
}

void test_tenths_accepts()
{
  assertTenths("0", 0);
  assertTenths("0.0", 0);
  assertTenths("-0.0", 0);
  assertTenths("107", 1070);
  assertTenths("107.2", 1072);
  assertTenths("+107.2", 1072);
  assertTenths("-5.5", -55);
  assertTenths("007.0", 70);
}

void test_tenths_rejects()
{
  const char *invalid[] = {"", "-", "+", ".5", "107.", "107.25", "1e2", " 107", "107 ",
                           "107,2", "abc", "0x10", "nan", "inf"};
  for (const char *text : invalid)
  {
    assertNotTenths(text);
  }
}

void test_tenths_unchanged_on_failure()
{
  long tenths = 1234;
  TEST_ASSERT_FALSE(parse_tenths("107.25", tenths));
  TEST_ASSERT_EQUAL(1234, tenths);
}

void test_tenths_huge_number_out_of_range()
{
  long tenths = 0;
  TEST_ASSERT_TRUE(parse_tenths("99999999999999999999", tenths));
  TEST_ASSERT_TRUE(tenths > 0);
  TEST_ASSERT_TRUE(tenths > MAX_TEMP * 10);
  TEST_ASSERT_TRUE(parse_tenths("-99999999999999999999", tenths));
  TEST_ASSERT_TRUE(tenths < 0);
  TEST_ASSERT_TRUE(tenths < MIN_TEMP * 10);
}

// Every whole °F in the range, sent the way the app sends it (°C rounded to
// 0.1, one decimal), parses to a °C inside the firmware's limits and, shown
// again the way the LCD shows it (units_toLocalTemperature), comes back
// unchanged.
static void assertRoundTrip(double minCelsius, double maxCelsius)
{
  long minFahrenheit = lround(minCelsius * 1.8 + 32);
  long maxFahrenheit = lround(maxCelsius * 1.8 + 32);
  for (long fahrenheit = minFahrenheit; fahrenheit <= maxFahrenheit; fahrenheit++)
  {
    char text[16];
    snprintf(text, sizeof(text), "%.1f", round((fahrenheit - 32) / 1.8 * 10) / 10);
    long tenths;
    TEST_ASSERT_TRUE_MESSAGE(parse_tenths(text, tenths), text);
    double celsius = tenths / 10.0;
    TEST_ASSERT_TRUE_MESSAGE(celsius >= minCelsius && celsius <= maxCelsius, text);
    TEST_ASSERT_EQUAL_MESSAGE(fahrenheit, lround(celsius * 1.8 + 32), text);
  }
}

void test_tenths_round_trip_cabinet()
{
  assertRoundTrip(MIN_TEMP, MAX_TEMP);
}

void test_tenths_round_trip_probe()
{
  assertRoundTrip(MIN_PROBE_TARGET, MAX_PROBE_TARGET);
}

void test_whole_number()
{
  long number;
  TEST_ASSERT_TRUE(parse_wholeNumber("0", number));
  TEST_ASSERT_EQUAL(0, number);
  TEST_ASSERT_TRUE(parse_wholeNumber("90", number));
  TEST_ASSERT_EQUAL(90, number);
  TEST_ASSERT_TRUE(parse_wholeNumber("-5", number));
  TEST_ASSERT_EQUAL(-5, number);

  const char *invalid[] = {"", "1.5", "90 ", "abc"};
  for (const char *text : invalid)
  {
    TEST_ASSERT_FALSE_MESSAGE(parse_wholeNumber(text, number), text);
  }
}

void test_decimal()
{
  double number;
  TEST_ASSERT_TRUE(parse_decimal("2.5", number));
  TEST_ASSERT_EQUAL_DOUBLE(2.5, number);
  TEST_ASSERT_TRUE(parse_decimal("0", number));
  TEST_ASSERT_EQUAL_DOUBLE(0, number);
  TEST_ASSERT_TRUE(parse_decimal("1e-3", number));
  TEST_ASSERT_EQUAL_DOUBLE(0.001, number);

  const char *invalid[] = {"", "abc", "nan", "inf", "2.5x"};
  for (const char *text : invalid)
  {
    TEST_ASSERT_FALSE_MESSAGE(parse_decimal(text, number), text);
  }
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_tenths_accepts);
  RUN_TEST(test_tenths_rejects);
  RUN_TEST(test_tenths_unchanged_on_failure);
  RUN_TEST(test_tenths_huge_number_out_of_range);
  RUN_TEST(test_tenths_round_trip_cabinet);
  RUN_TEST(test_tenths_round_trip_probe);
  RUN_TEST(test_whole_number);
  RUN_TEST(test_decimal);
  return UNITY_END();
}
