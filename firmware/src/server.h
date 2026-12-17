#ifndef SERVER_H
#define SERVER_H

#include "status.h"

typedef void (*CommandEventHandler)(char *data);

// commandEventHandler receives the internal "wifiConnected" and
// "wifiDisconnected" events, on the loop task.
void ws_init(status_state *state, CommandEventHandler commandEventHandler);
void ws_loop(unsigned long now);
bool ws_wifiConnected();

#endif // SERVER_H
