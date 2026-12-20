#ifndef PARSE_H
#define PARSE_H

// Command value parsers. C library only, so they build and are tested on the
// host (pio test -e native).

// True with the number when text is a whole integer and nothing else.
bool parse_wholeNumber(const char *text, long &number);

// True with the number when text is a finite decimal number and nothing else.
bool parse_decimal(const char *text, double &number);

// True with the number in tenths when text is a decimal with at most one
// digit after the point (^[+-]?\d+(\.\d)?$) and nothing else. Parsed as an
// integer to avoid float edge cases; a huge number stops growing past 9999999
// degrees, which is still out of every range. tenths is set only on success.
bool parse_tenths(const char *text, long &tenths);

#endif // PARSE_H
