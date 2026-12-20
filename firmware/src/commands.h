#ifndef COMMANDS_H
#define COMMANDS_H

#include <Arduino.h>

// Commands from MQTT and the WebSocket are copied into one queue and handled in
// loop(), so they all run on the loop task (review C4, C6).

#define COMMAND_KEY_LENGTH 15   // longest accepted key, without the terminator
#define COMMAND_VALUE_LENGTH 47 // longest accepted value, without the terminator
#define COMMAND_QUEUE_LENGTH 8

// A command: the key (e.g. "targetTemp") and its plain value (e.g. "107.2").
struct Command
{
  char key[COMMAND_KEY_LENGTH + 1];
  char value[COMMAND_VALUE_LENGTH + 1];
};

void commands_init();

// Copies a key and a value (neither null-terminated) into the queue. Returns
// false and logs when either is too long or the queue is full. Safe from any task.
bool commands_enqueue(const char *key, size_t keyLength, const uint8_t *value, size_t valueLength);

// Queues a legacy "setKey=value" command under its key: setTemp becomes
// targetTemp, any other setX becomes x with its first letter lowercased
// (setCookTime -> cookTime, setProbe1Target -> probe1Target, setKp -> kp).
// Returns false and logs when it has no "=" or does not start with "set".
bool commands_enqueueLegacy(const uint8_t *data, size_t length);

// Takes the next command. Returns false when the queue is empty.
bool commands_dequeue(Command *command);

#endif // COMMANDS_H
