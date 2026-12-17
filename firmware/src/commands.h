#ifndef COMMANDS_H
#define COMMANDS_H

#include <Arduino.h>

// Commands from MQTT and the WebSocket are copied into one queue and handled in
// loop(), so they all run on the loop task (review C4, C6).

#define COMMAND_MAX_LENGTH 63 // longest accepted command, without the terminator
#define COMMAND_QUEUE_LENGTH 8

void commands_init();

// Copies a received command (not null-terminated) into the queue. Returns false
// and logs when it is too long or the queue is full. Safe from any task.
bool commands_enqueue(const uint8_t *data, size_t length);

// Takes the next command, null-terminated, into a buffer of
// COMMAND_MAX_LENGTH + 1 bytes. Returns false when the queue is empty.
bool commands_dequeue(char *command);

#endif // COMMANDS_H
