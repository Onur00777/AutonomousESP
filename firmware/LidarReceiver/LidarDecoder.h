#pragma once

#include <stdint.h>
#include <string.h>

inline uint32_t crc32(const uint8_t* bytes, size_t size) {
  uint32_t crc = 0xffffffff;
  for (size_t i = 0; i < size; ++i) {
    crc ^= bytes[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ (crc & 1 ? 0xedb88320 : 0);
    }
  }
  return ~crc;
}

struct LidarScan {
  uint32_t sequence;
  uint32_t milliseconds;
  uint16_t distances[360];
};

class LidarDecoder {
 public:
  bool push(uint8_t byte, LidarScan& scan) {
    buffer[used++] = byte;
    if (used <= 4 && memcmp(buffer, "LDR2", used) != 0) {
      used = byte == 'L' ? 1 : 0;
      buffer[0] = byte;
      return false;
    }
    if (used < sizeof(buffer)) return false;
    if (crc32(buffer, 732) != read32(732)) {
      resync();
      return false;
    }
    scan.sequence = read32(4);
    scan.milliseconds = read32(8);
    for (int i = 0; i < 360; ++i) {
      const int pos = 12 + 2 * i;
      scan.distances[i] = buffer[pos] | (buffer[pos + 1] << 8);
    }
    used = 0;
    return true;
  }

 private:
  uint8_t buffer[736];
  size_t used = 0;

  uint32_t read32(size_t pos) const {
    uint32_t value = 0;
    for (int i = 0; i < 4; ++i) {
      value |= uint32_t(buffer[pos + i]) << (8 * i);
    }
    return value;
  }

  // A lost byte can leave the next header inside the rejected frame.
  void resync() {
    for (size_t i = 1; i < used; ++i) {
      size_t remaining = used - i;
      if (memcmp(buffer + i, "LDR2", remaining < 4 ? remaining : 4) == 0) {
        memmove(buffer, buffer + i, remaining);
        used = remaining;
        return;
      }
    }
    used = 0;
  }
};
