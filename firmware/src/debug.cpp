#include "config.h"

#ifdef DEBUG_PROBE
#include <Arduino.h>
#include <ArduinoJson.h>
#include "mqtt.h"

JsonDocument debug_Json;
char debug_jsonBuffer[192];

#ifdef MQTT_ENABLED
char mqtt_debugTopic[25] = "";
#endif

void debug_sendProbeDebug(int deviceNumber, int input, float volts, float ohms, int state, double temperature)
{

    debug_Json.clear();
    debug_Json["device"] = deviceNumber;
    debug_Json["input"] = input;
    debug_Json["volts"] = volts;
    debug_Json["ohms"] = ohms;
    debug_Json["state"] = state;
    debug_Json["temperature"] = temperature;
    serializeJson(debug_Json, debug_jsonBuffer, sizeof(debug_jsonBuffer));

    Serial.println(debug_jsonBuffer);

#ifdef MQTT_ENABLED
    if (strlen(mqtt_debugTopic) == 0)
    {
        sprintf(mqtt_debugTopic, MQTT_DEBUG_TOPIC, mqtt_chipId());
    }

    mqtt_sendMessage(mqtt_debugTopic, debug_jsonBuffer, false);
#endif
}

void debug_sendPidSettings(double kp, double ki, double kd)
{

    debug_Json.clear();
    debug_Json["kp"] = kp;
    debug_Json["ki"] = ki;
    debug_Json["kd"] = kd;
    serializeJson(debug_Json, debug_jsonBuffer, sizeof(debug_jsonBuffer));

    Serial.println(debug_jsonBuffer);

#ifdef MQTT_ENABLED
    if (strlen(mqtt_debugTopic) == 0)
    {
        sprintf(mqtt_debugTopic, MQTT_DEBUG_TOPIC, mqtt_chipId());
    }

    mqtt_sendMessage(mqtt_debugTopic, debug_jsonBuffer, true);
#endif
}

#endif // DEBUG_PROBE