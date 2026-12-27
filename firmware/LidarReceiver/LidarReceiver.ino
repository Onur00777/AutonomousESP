#include "LidarDecoder.h"

LidarDecoder decoder;
LidarScan scan;

void setup() {
  Serial.setRxBufferSize(4096);
  Serial.begin(921600);
}

void loop() {
  while (Serial.available()) {
    const int byte = Serial.read();
    if (byte < 0 || !decoder.push(uint8_t(byte), scan)) continue;
    // Only verified raw ranges are available here for future perception.
    Serial.print("LDR2 OK ");
    Serial.println(scan.sequence);
  }
}
