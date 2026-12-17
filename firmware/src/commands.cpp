#include <Arduino.h>
#include "commands.h"

static QueueHandle_t commands_queue = nullptr;

void commands_init()
{
  commands_queue = xQueueCreate(COMMAND_QUEUE_LENGTH, COMMAND_MAX_LENGTH + 1);
}

bool commands_enqueue(const uint8_t *data, size_t length)
{
  if (length > COMMAND_MAX_LENGTH)
  {
    Serial.printf("Command dropped: %u characters, more than %d\n", (unsigned)length, COMMAND_MAX_LENGTH);
    return false;
  }

  char command[COMMAND_MAX_LENGTH + 1];
  memcpy(command, data, length);
  command[length] = '\0';

  if (commands_queue == nullptr || xQueueSend(commands_queue, command, 0) != pdTRUE)
  {
    Serial.println("Command dropped: queue full");
    return false;
  }
  return true;
}

bool commands_dequeue(char *command)
{
  return commands_queue != nullptr && xQueueReceive(commands_queue, command, 0) == pdTRUE;
}
