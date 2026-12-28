#pragma once

#include "Driver.h"

constexpr int commandSize = 72;  // Largest reply

// VCU2 has 56 bytes. VCU3 answers scans with motion samples and is 8 bytes longer. VCU4 also tells which
// groups of the scan are cones, 8 bytes more. Returns the size.
inline int encodeCommand(uint8_t (&bytes)[commandSize], uint32_t sequence, const Command& command) {
  memcpy(bytes, !command.sensing ? "VCU2" : command.recognizing ? "VCU4" : "VCU3", 4);
  const auto clampU16 = [](float v) -> uint16_t {
    const long rounded = lroundf(v);
    return uint16_t(rounded < 0 ? 0 : (rounded > 65535 ? 65535 : rounded));
  };
  const uint16_t fields[] = {
    uint16_t(command.steering), command.throttle, command.brake,
    uint16_t(int16_t(lroundf(command.target.x * 1000))), uint16_t(int16_t(lroundf(command.target.y * 1000))),
    command.cones, clampU16(command.speed * 1000),
    clampU16(command.targetSpeed * 1000)
  };
  for (int i = 0; i < 4; ++i) bytes[4 + i] = sequence >> (8 * i);
  for (int i = 0; i < 8; ++i) {
    bytes[8 + 2 * i] = fields[i];
    bytes[9 + 2 * i] = fields[i] >> 8;
  }
  for (int i = 0; i < Corridor::capacity; ++i) {
    const int16_t x = lroundf(command.line[i].x * 1000);
    const int16_t y = lroundf(command.line[i].y * 1000);
    bytes[24 + i * 4] = uint16_t(x);
    bytes[25 + i * 4] = uint16_t(x) >> 8;
    bytes[26 + i * 4] = uint16_t(y);
    bytes[27 + i * 4] = uint16_t(y) >> 8;
  }
  int size = 52;
  if (command.sensing) {
    const uint16_t extra[] = {clampU16(command.grip * 1000), uint16_t(int16_t(lroundf(bound(command.slip, 0, 30) * 1000))),
                              clampU16(command.pedalLimit * 1000), command.health};
    for (const uint16_t value : extra) {
      bytes[size++] = value;
      bytes[size++] = value >> 8;
    }
    for (int i = 0; command.recognizing && i < 8; ++i) bytes[size++] = uint8_t(command.coneMask >> (8 * i));
  }
  const uint32_t crc = crc32(bytes, size);
  for (int i = 0; i < 4; ++i) bytes[size++] = crc >> (8 * i);
  return size;
}
