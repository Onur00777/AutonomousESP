#include "../firmware/LidarReceiver/ControlPacket.h"
#include <cstdio>
#include <cstdlib>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

// Host harness for the same decoder and driver used on the microcontroller. The board plans the racing line on its
// other core. Here SLICES pieces of that work follow every scan, so that runs stay repeatable.
int main() {
#ifdef _WIN32
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  static Driver driver;
  const char* pace = std::getenv("SLICES");
  const int slices = pace ? std::atoi(pace) : 8;
  LidarScan scan;
  LidarDecoder decoder;
  int byte;
  while ((byte = std::getchar()) != EOF) {
    if (!decoder.push(uint8_t(byte), scan)) continue;
    uint8_t packet[commandSize];
    std::fwrite(packet, 1, encodeCommand(packet, scan.sequence, driver.drive(scan)), stdout);
    std::fflush(stdout);
    for (int i = 0; i < slices && driver.think(); ++i) {}
  }
}
