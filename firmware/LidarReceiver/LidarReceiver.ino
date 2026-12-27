#include "ControlPacket.h"

// Headroom over the 8 KB default. Large buffers still belong in static storage, see tests/stack.cjs.
SET_LOOP_TASK_STACK_SIZE(16 * 1024);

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
