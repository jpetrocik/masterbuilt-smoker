#include "config.h"

#ifdef MQTT_ENABLED
#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <lwip/dns.h>
#include <lwip/tcpip.h>
#include "mqtt.h"
#include "commands.h"

WiFiClient mqtt_wifiClient;
PubSubClient mqtt_client(mqtt_wifiClient);
char *mqtt_statusTopic;
char *mqtt_commandTopic;
char *mqtt_setTopic;       // smoker/<id>/set/+, subscribed
size_t mqtt_setPrefixLength; // length of smoker/<id>/set/, the topic before the key
char *mqtt_presenceTopic;
bool mqtt_inited = false;

int mqtt_reconnectAttemptCounter = 0;
unsigned long mqtt_lastReconnectAttempt = 0;
unsigned long mqtt_reconnectDelay = 0;
bool mqtt_wifiWasDown = true;

char clientId[25];

// Non-blocking DNS lookup of MQTT_SERVER. WiFi.hostByName() waits up to 15 s,
// which would stall the loop past the watchdog (review S1).
enum DnsState
{
  DNS_IDLE,
  DNS_PENDING,
  DNS_DONE,
  DNS_FAILED
};
static volatile DnsState mqtt_dnsState = DNS_IDLE;
static uint32_t mqtt_brokerAddress = 0;

static void mqtt_dnsFound(const char *name, const ip_addr_t *address, void *arg)
{
  if (address != nullptr && IP_IS_V4(address))
  {
    mqtt_brokerAddress = ip_2_ip4(address)->addr;
    mqtt_dnsState = DNS_DONE;
  }
  else
  {
    mqtt_dnsState = DNS_FAILED;
  }
}

// Runs on the lwIP thread, where dns_gethostbyname() must be called.
static void mqtt_dnsStart(void *arg)
{
  ip_addr_t address;
  err_t result = dns_gethostbyname(MQTT_SERVER, &address, mqtt_dnsFound, nullptr);
  if (result == ERR_OK)
  {
    mqtt_dnsFound(MQTT_SERVER, &address, nullptr);
  }
  else if (result != ERR_INPROGRESS)
  {
    mqtt_dnsState = DNS_FAILED;
  }
}

uint32_t mqtt_chipId()
{
  uint64_t mac = ESP.getEfuseMac();
  uint32_t chipId = ((mac >> 40) & 0xFF) | (((mac >> 32) & 0xFF) << 8);
  return chipId;
}

// Called from mqtt_client.loop(). set/<key> carries the plain value; the
// legacy command topic carries setKey=value.
void mqtt_callback(char *topic, byte *payload, unsigned int length)
{
  if (strncmp(topic, mqtt_setTopic, mqtt_setPrefixLength) == 0)
  {
    const char *key = topic + mqtt_setPrefixLength;
    commands_enqueue(key, strlen(key), payload, length);
  }
  else if (strcmp(topic, mqtt_commandTopic) == 0)
  {
    commands_enqueueLegacy(payload, length);
  }
}

void mqtt_init()
{
  if (strlen(MQTT_SERVER) == 0 || mqtt_inited)
    return;

  mqtt_inited = true;

  uint32_t chipId = mqtt_chipId();

  snprintf(clientId, sizeof(clientId), "%s%d", MQTT_CLIENT_ID_PREFIX, chipId);

  mqtt_statusTopic = (char *)malloc(strlen(MQTT_STATUS_TOPIC) + 5 /*chipId*/ + 1 /*null*/);
  sprintf(mqtt_statusTopic, MQTT_STATUS_TOPIC, chipId);

  mqtt_commandTopic = (char *)malloc(strlen(MQTT_COMMAND_TOPIC) + 5 /*chipId*/ + 1 /*null*/);
  sprintf(mqtt_commandTopic, MQTT_COMMAND_TOPIC, chipId);

  mqtt_setTopic = (char *)malloc(strlen(MQTT_SET_TOPIC) + 5 /*chipId*/ + 1 /*null*/);
  sprintf(mqtt_setTopic, MQTT_SET_TOPIC, chipId);
  mqtt_setPrefixLength = strlen(mqtt_setTopic) - 1; // without the +

  mqtt_presenceTopic = (char *)malloc(strlen(MQTT_PRESENCE_TOPIC) + 5 /*chipId*/ + 1 /*null*/);
  sprintf(mqtt_presenceTopic, MQTT_PRESENCE_TOPIC, chipId);

  mqtt_wifiClient.setTimeout(MQTT_TIMEOUT_S); // TCP connect timeout
  mqtt_client.setSocketTimeout(MQTT_TIMEOUT_S); // wait for the broker's reply
  mqtt_client.setCallback(mqtt_callback);
  mqtt_client.setBufferSize(MQTT_BUFFER_SIZE);
}

static void mqtt_scheduleRetry()
{
  mqtt_reconnectAttemptCounter++;
  mqtt_reconnectDelay = sq(mqtt_reconnectAttemptCounter) * 1000UL;
  if (mqtt_reconnectDelay > 30000)
    mqtt_reconnectDelay = 30000;
  mqtt_lastReconnectAttempt = millis();

  Serial.print("Will reattempt to connect in ");
  Serial.print(mqtt_reconnectDelay / 1000);
  Serial.println(" seconds");
}

void mqtt_connect()
{
  if (millis() - mqtt_lastReconnectAttempt < mqtt_reconnectDelay)
    return;

  switch (mqtt_dnsState)
  {
  case DNS_IDLE:
    mqtt_dnsState = DNS_PENDING;
    if (tcpip_callback(mqtt_dnsStart, nullptr) != ERR_OK)
    {
      mqtt_dnsState = DNS_FAILED;
    }
    return;
  case DNS_PENDING:
    return;
  case DNS_FAILED:
    Serial.print("Failed to look up ");
    Serial.println(MQTT_SERVER);
    mqtt_dnsState = DNS_IDLE;
    mqtt_scheduleRetry();
    return;
  case DNS_DONE:
    mqtt_dnsState = DNS_IDLE; // look the name up again before the next attempt
    break;
  }

  Serial.println("Connecting to MQTT Server....");
  mqtt_client.setServer(IPAddress(mqtt_brokerAddress), MQTT_PORT);

  // Configure Last Will and Testament (LWT)
  // willTopic: presence topic
  // willQos: 1
  // willRetain: true
  // willMessage: "offline"
  if (mqtt_client.connect(clientId, mqtt_presenceTopic, 1, true, "offline"))
  {
    Serial.println("Connected to MQTT Server");
    mqtt_client.subscribe(mqtt_setTopic, 1);
    mqtt_client.subscribe(mqtt_commandTopic, 1); // legacy, until the server uses set/

    // Publish birth message ("online") with QoS 1 and retain true
    mqtt_client.publish(mqtt_presenceTopic, "online", true);

    mqtt_reconnectAttemptCounter = 0;
    mqtt_reconnectDelay = 0;
  }
  else
  {
    Serial.print("Failed to connect to ");
    Serial.println(MQTT_SERVER);
    mqtt_scheduleRetry();
  }
}

void mqtt_loop()
{
  if (!mqtt_inited)
    return;

  // Don't try MQTT without Wi-Fi; start the back-off again when it comes back.
  if (!WiFi.isConnected())
  {
    mqtt_wifiWasDown = true;
    return;
  }
  if (mqtt_wifiWasDown)
  {
    mqtt_wifiWasDown = false;
    mqtt_reconnectAttemptCounter = 0;
    mqtt_reconnectDelay = 0;
  }

  if (!mqtt_client.connected())
  {
    mqtt_connect();
  }
  else
  {
    mqtt_client.loop();
  }
}

bool mqtt_isConnected()
{
  return mqtt_client.connected();
}

void mqtt_sendStatus(const char *jsonStatusMsg)
{
  if (mqtt_client.connected())
  {
    mqtt_client.publish(mqtt_statusTopic, jsonStatusMsg, true);
  }
}

void mqtt_sendMessage(const char *topic, const char *jsonStatusMsg, boolean retain)
{
  if (mqtt_client.connected())
  {
    mqtt_client.publish(topic, jsonStatusMsg, retain);
  }
}

#endif
