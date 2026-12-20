#ifndef RESUME_H
#define RESUME_H

#include "status.h"

// Keeps the cook settings in RTC memory, which survives every reset except a
// power loss, so a cook carries on after a watchdog, software (OTA) or crash
// reset (review S1).

// Name of the reason for the last reset, for the status.
const char *resume_bootReasonName();

// At boot: restores the cook into state when the reset reason allows it, the
// saved data is valid, and fewer than RESUME_MAX_COUNT resumes happened within
// RESUME_WINDOW_MS. Returns true when the cook was restored.
bool resume_restore(status_state *state, unsigned long now);

// Saves the running cook. Call regularly while the target is non-zero.
void resume_save(const status_state *state, unsigned long now);

// Forgets the saved cook. Call when the cook ends.
void resume_clear();

#endif // RESUME_H
