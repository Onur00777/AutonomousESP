#include "../firmware/LidarReceiver/ControlPacket.h"
#include <cstdio>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

// Host harness for the same decoder and driver used on the microcontroller.
int main() {
#ifdef _WIN32
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  Driver driver;
  LidarScan scan;
  LidarDecoder decoder;
  int byte;
  while ((byte = std::getchar()) != EOF) {
    if (!decoder.push(uint8_t(byte), scan)) continue;
    uint8_t packet[commandSize];
    encodeCommand(packet, scan.sequence, driver.drive(scan));
    std::fwrite(packet, 1, sizeof(packet), stdout);
    std::fflush(stdout);
  }
}
