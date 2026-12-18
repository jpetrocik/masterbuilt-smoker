#include <Arduino.h>
#include "commands.h"

static QueueHandle_t commands_queue = nullptr;

void commands_init()
{
  commands_queue = xQueueCreate(COMMAND_QUEUE_LENGTH, sizeof(Command));
}

bool commands_enqueue(const char *key, size_t keyLength, const uint8_t *value, size_t valueLength)
{
  if (keyLength > COMMAND_KEY_LENGTH || valueLength > COMMAND_VALUE_LENGTH)
  {
    Serial.printf("Command dropped: key or value too long (%u, %u characters)\n", (unsigned)keyLength,
                  (unsigned)valueLength);
    return false;
  }

  Command command;
  memcpy(command.key, key, keyLength);
  command.key[keyLength] = '\0';
  memcpy(command.value, value, valueLength);
  command.value[valueLength] = '\0';

  if (commands_queue == nullptr || xQueueSend(commands_queue, &command, 0) != pdTRUE)
  {
    Serial.println("Command dropped: queue full");
    return false;
  }
  return true;
}

bool commands_enqueueLegacy(const uint8_t *data, size_t length)
{
  const uint8_t *equals = (const uint8_t *)memchr(data, '=', length);
  size_t nameLength = equals != nullptr ? equals - data : 0;
  if (nameLength <= 3 || memcmp(data, "set", 3) != 0)
  {
    Serial.println("Command dropped: not setKey=value");
    return false;
  }

  const uint8_t *value = equals + 1;
  size_t valueLength = length - nameLength - 1;

  if (nameLength == 7 && memcmp(data, "setTemp", 7) == 0)
  {
    return commands_enqueue("targetTemp", 10, value, valueLength);
  }

  char key[COMMAND_KEY_LENGTH + 1];
  size_t keyLength = nameLength - 3;
  if (keyLength > COMMAND_KEY_LENGTH)
  {
    Serial.println("Command dropped: key too long");
    return false;
  }
  memcpy(key, data + 3, keyLength);
  key[0] = tolower(key[0]);
  return commands_enqueue(key, keyLength, value, valueLength);
}

bool commands_dequeue(Command *command)
{
  return commands_queue != nullptr && xQueueReceive(commands_queue, command, 0) == pdTRUE;
}
