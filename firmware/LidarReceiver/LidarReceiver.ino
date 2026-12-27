#include "ControlPacket.h"

LidarDecoder decoder;
LidarScan scan;
Driver driver;

void setup() {
  Serial.setRxBufferSize(4096);
  Serial.begin(921600);
}

void loop() {
  while (Serial.available()) {
    const int byte = Serial.read();
    if (byte < 0 || !decoder.push(uint8_t(byte), scan)) continue;
    const Command command = driver.drive(scan);
    uint8_t packet[commandSize];
    encodeCommand(packet, scan.sequence, command);
    Serial.write(packet, sizeof(packet));
  }
}
