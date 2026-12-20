#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <esp_task_wdt.h>
#include "config.h"

// Wi-Fi credentials live in the git-ignored secrets.h (review Q2).
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "src/secrets.h is missing: copy src/secrets.h.example to src/secrets.h and fill in the Wi-Fi credentials"
#endif

#ifdef OTA_ENABLED
#include <ArduinoOTA.h>
#endif

#ifdef MQTT_ENABLED
#include "mqtt.h"
#endif

#include "server.h"
#include "status.h"
#include "commands.h"
#include "heater.h"

#define WIFI_RECONNECT_FALLBACK_MS 30000

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

status_state *ws_currentState;
WifiStateHandler ws_wifiStateHandler;
unsigned long ws_lastClientNotify = 0;

bool ws_wifiUp = false; // last state reported to the handler
unsigned long ws_lastReconnectAttempt = 0;

void ws_initWiFi()
{
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.print("Attempting to connect to ");
    Serial.println(WIFI_SSID);
}

bool ws_wifiConnected()
{
    return ws_wifiUp;
}

void ws_notifyClients(char *body)
{
    Serial.println("Notifying all clients");
    ws.textAll(body);
}

// Runs on the AsyncTCP task: only copy the command; loop() handles it.
void ws_handleWebSocketMessage(void *arg, uint8_t *data, size_t len)
{
    AwsFrameInfo *info = (AwsFrameInfo *)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT)
    {
        commands_enqueueLegacy(data, len);
    }
}

void ws_onEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len)
{
    if (type == WS_EVT_DATA)
    {
        ws_handleWebSocketMessage(arg, data, len);
    }
}

void ws_initWebSocket()
{
    ws.onEvent(ws_onEvent);
    server.addHandler(&ws);
}

#ifdef OTA_ENABLED
void ws_initOTAUpdates()
{
    Serial.println("Enabling OTA Updates");

    // Port defaults to 8266
    // ArduinoOTA.setPort(8266);

    ArduinoOTA.setHostname("smoker");

    // No authentication (review S5: accepted risk, see NOTES.md)

    // The upload blocks loop(), so the heater is held off until it ends or
    // fails (review S1).
    ArduinoOTA.onStart([]()
                       {
    heater_holdOff(true);
    Serial.println("OTA Update Start...."); });
    ArduinoOTA.onEnd([]()
                     { Serial.println("\nOTA Update Finished"); });
    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total)
                          {
    esp_task_wdt_reset();
    Serial.printf("Progress: %u%%\r", (progress / (total / 100))); });
    ArduinoOTA.onError([](ota_error_t error)
                       {
    heater_holdOff(false);
    Serial.printf("Error[%u]: ", error);
    if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
    else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
    else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
    else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
    else if (error == OTA_END_ERROR) Serial.println("End Failed"); });
    ArduinoOTA.begin();
}
#endif // OTA_ENABLED

void ws_init(status_state *state, WifiStateHandler wifiStateHandler)
{
    ws_currentState = state;
    ws_wifiStateHandler = wifiStateHandler;

    ws_initWiFi();

    ws_initWebSocket();

#ifdef OTA_ENABLED
    ws_initOTAUpdates();
#endif // OTA_ENABLED

#ifdef MQTT_ENABLED
    mqtt_init();
#endif

    server.begin();
}

// Reports Wi-Fi transitions once each, and falls back to WiFi.reconnect() when
// the core's auto-reconnect has not succeeded for a while.
void ws_checkWiFi(unsigned long now)
{
    bool connected = WiFi.isConnected();

    if (connected && !ws_wifiUp)
    {
        ws_wifiUp = true;
        Serial.print("Connected to ");
        Serial.print(WIFI_SSID);
        Serial.print(", IP address ");
        Serial.println(WiFi.localIP());
        ws_wifiStateHandler(true);
    }
    else if (!connected && ws_wifiUp)
    {
        ws_wifiUp = false;
        ws_lastReconnectAttempt = now;
        Serial.println("Disconnected from WiFi access point");
        ws_wifiStateHandler(false);
    }
    else if (!connected && now - ws_lastReconnectAttempt >= WIFI_RECONNECT_FALLBACK_MS)
    {
        ws_lastReconnectAttempt = now;
        Serial.println("Still no WiFi, reconnecting");
        WiFi.reconnect();
    }
}

void ws_loop(unsigned long now)
{
    ws_checkWiFi(now);

#ifdef OTA_ENABLED
    ArduinoOTA.handle();
#endif

#ifdef MQTT_ENABLED
    mqtt_loop();
#endif

    if (now - ws_lastClientNotify > 5000)
    {
        ws_lastClientNotify = now;

        char *jsonString = status_stateJson(ws_currentState);
        ws_notifyClients(jsonString);
#ifdef MQTT_ENABLED
        mqtt_sendStatus(jsonString);
#endif
    }
}
