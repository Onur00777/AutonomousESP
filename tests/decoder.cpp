#include "../firmware/LidarReceiver/LidarDecoder.h"
#include <cassert>
#include <cstdio>

int main() {
  LidarDecoder decoder;
  LidarScan scan;
  unsigned frames = 0;
  int byte;
  while ((byte = std::getchar()) != EOF) {
    if (!decoder.push(uint8_t(byte), scan)) continue;
    assert(scan.sequence == (frames == 0 ? 1 : 4));
    assert(scan.milliseconds == 50 * scan.sequence);
    assert(scan.distances[0] == 1840);
    assert(scan.distances[90] == 2840);
    assert(scan.distances[359] == 1844);
    ++frames;
  }
  assert(frames == 2);
}
