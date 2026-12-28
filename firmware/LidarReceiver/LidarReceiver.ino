#include "Tasks.h"

void setup() {
  Serial.setRxBufferSize(4096);
  Serial.begin(921600);
  tasks::start();
}

// The tasks do all the work. End the one that Arduino runs loop() in.
void loop() {
  vTaskDelete(nullptr);
}
