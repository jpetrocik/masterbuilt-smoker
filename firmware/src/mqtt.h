#ifndef MQTT_H
#define MQTT_H

#include "config.h"

#ifdef MQTT_ENABLED
#include <Arduino.h>

void mqtt_init();
void mqtt_loop();
bool mqtt_isConnected();
void mqtt_sendStatus(const char *jsonStatusMsg);
void mqtt_sendMessage(const char *topic, const char *jsonStatusMsg, boolean retain);
uint32_t mqtt_chipId();

#endif // MQTT_ENABLED
#endif // MQTT_H
