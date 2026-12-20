#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include "parse.h"

bool parse_wholeNumber(const char *text, long &number)
{
  char *end;
  number = strtol(text, &end, 10);
  return end != text && *end == '\0';
}

bool parse_decimal(const char *text, double &number)
{
  char *end;
  number = strtod(text, &end);
  return end != text && *end == '\0' && isfinite(number);
}

bool parse_tenths(const char *text, long &tenths)
{
  const char *p = text;
  bool negative = *p == '-';
  if (*p == '+' || *p == '-')
  {
    p++;
  }
  if (!isdigit((unsigned char)*p))
  {
    return false;
  }
  long number = 0;
  while (isdigit((unsigned char)*p))
  {
    if (number < 1000000)
    {
      number = number * 10 + (*p - '0');
    }
    p++;
  }
  number *= 10;
  if (*p == '.')
  {
    p++;
    if (!isdigit((unsigned char)*p))
    {
      return false;
    }
    number += *p - '0';
    p++;
  }
  if (*p != '\0')
  {
    return false;
  }
  tenths = negative ? -number : number;
  return true;
}
