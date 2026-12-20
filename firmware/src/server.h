#ifndef SERVER_H
#define SERVER_H

#include "status.h"

typedef void (*WifiStateHandler)(bool connected);

// wifiStateHandler is called on the loop task each time Wi-Fi connects or drops.
// WebSocket text messages are legacy setKey=value commands.
void ws_init(status_state *state, WifiStateHandler wifiStateHandler);
void ws_loop(unsigned long now);
bool ws_wifiConnected();

#endif // SERVER_H
