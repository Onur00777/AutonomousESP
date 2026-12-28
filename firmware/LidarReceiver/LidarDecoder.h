#pragma once

#include <stdint.h>
#include <string.h>
#include "Motion.h"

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
  bool teamCar = false;  // Drive the team car instead of the default one
  uint8_t mission = 0;   // What to drive, see Mission in KnownLayout.h
  uint8_t laps = 0;      // Laps to drive before stopping, 0 for ever
  bool recognize = false;  // Tell cones from other objects
  bool hasMotion = false;
  MotionSample motion[motionSamples];  // At 120 Hz, oldest first. The last one belongs to the scan.
};

class LidarDecoder {
 public:
  bool push(uint8_t byte, LidarScan& scan) {
    buffer[used++] = byte;
    if (used <= 4 && !header(buffer, used)) {
      used = byte == 'L' ? 1 : 0;
      buffer[0] = byte;
      return false;
    }
    // LDR: scan only, LDS: scan with motion samples
    const size_t length = used > 2 && buffer[2] == 'S' ? sizeof(buffer) : scanSize;
    if (used < length) return false;
    if (crc32(buffer, length - 4) != read32(length - 4)) {
      resync();
      return false;
    }
    scan.teamCar = buffer[3] == 'T';
    scan.sequence = read32(4);
    // The time has 24 bits. The byte above: mission (2 bits), recognize (1), laps (5).
    scan.milliseconds = read32(8) & 0xffffff;
    scan.mission = buffer[11] >> 6;
    scan.recognize = buffer[11] & 32;
    scan.laps = buffer[11] & 31;
    for (int i = 0; i < 360; ++i) {
      const int pos = 12 + 2 * i;
      scan.distances[i] = buffer[pos] | (buffer[pos + 1] << 8);
    }
    scan.hasMotion = length > scanSize;
    for (int i = 0; scan.hasMotion && i < motionSamples; ++i) {
      const int pos = scanSize - 4 + 14 * i;
      MotionSample& m = scan.motion[i];
      m = {0.01f * read16(pos), 0.01f * read16(pos + 2), 0.001f * read16(pos + 4), {}};
      for (int k = 0; k < 4; ++k) m.wheel[k] = 0.01f * read16(pos + 6 + 2 * k);
    }
    used = 0;
    return true;
  }

 private:
  static constexpr size_t scanSize = 736;
  uint8_t buffer[scanSize + 14 * motionSamples];
  size_t used = 0;

  // The last letter is 2 for the default car and T for the team car, only if this build knows it.
  static bool header(const uint8_t* bytes, size_t size) {
#ifdef TEAM_CAR
    if (memcmp(bytes, "LDRT", size) == 0 || memcmp(bytes, "LDST", size) == 0) return true;
#endif
    return memcmp(bytes, "LDR2", size) == 0 || memcmp(bytes, "LDS2", size) == 0;
  }

  int16_t read16(size_t pos) const { return int16_t(buffer[pos] | (buffer[pos + 1] << 8)); }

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
      if (header(buffer + i, remaining < 4 ? remaining : 4)) {
        memmove(buffer, buffer + i, remaining);
        used = remaining;
        return;
      }
    }
    used = 0;
  }
};
