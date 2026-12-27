#pragma once

#include "Driver.h"

constexpr int commandSize = 56;

inline void encodeCommand(uint8_t (&bytes)[commandSize], uint32_t sequence, const Command& command) {
  memcpy(bytes, "VCU2", 4);
  const int16_t fields[] = {
    command.steering, int16_t(command.throttle), int16_t(command.brake),
    int16_t(lroundf(command.target.x * 1000)), int16_t(lroundf(command.target.y * 1000)),
    int16_t(command.cones), int16_t(lroundf(command.speed * 1000)),
    int16_t(lroundf(command.targetSpeed * 1000))
  };
  for (int i = 0; i < 4; ++i) bytes[4 + i] = sequence >> (8 * i);
  for (int i = 0; i < 8; ++i) {
    bytes[8 + 2 * i] = uint16_t(fields[i]);
    bytes[9 + 2 * i] = uint16_t(fields[i]) >> 8;
  }
  for (int i = 0; i < Corridor::capacity; ++i) {
    const int16_t x = lroundf(command.line[i].x * 1000);
    const int16_t y = lroundf(command.line[i].y * 1000);
    bytes[24 + i * 4] = uint16_t(x);
    bytes[25 + i * 4] = uint16_t(x) >> 8;
    bytes[26 + i * 4] = uint16_t(y);
    bytes[27 + i * 4] = uint16_t(y) >> 8;
  }
  const uint32_t crc = crc32(bytes, 52);
  for (int i = 0; i < 4; ++i) bytes[52 + i] = crc >> (8 * i);
}
