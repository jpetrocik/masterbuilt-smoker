#ifndef PROBETARGETS_H
#define PROBETARGETS_H

#include <stdint.h>

// True when at least one probe has a target (> 0) and every probe that has one
// is at it (atTarget[i], the probe alarm). C library only, so it builds and is
// tested on the host (pio test -e native).
bool probeTargets_allReached(const double targets[], const bool atTarget[], uint8_t count);

#endif // PROBETARGETS_H
