#ifndef PROBETARGETS_H
#define PROBETARGETS_H

#include <stdint.h>

// Whether the probes with a target (> 0) are at it (atTarget[i], the probe
// alarm). all = true: every probe with a target is at it; all = false: any
// probe with a target is. False when no probe has a target; a probe without a
// target is ignored. C library only, so it builds and is tested on the host
// (pio test -e native).
bool probeTargets_reached(const double targets[], const bool atTarget[], uint8_t count, bool all = true);

#endif // PROBETARGETS_H
