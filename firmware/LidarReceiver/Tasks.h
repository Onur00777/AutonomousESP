#pragma once

#include <Arduino.h>
#include "ControlPacket.h"

// Three FreeRTOS tasks share the two cores. All their memory is static.
//   link   core 0, priority 3   bytes from the serial port -> newest scan
//   drive  core 1, priority 2   scan -> command and reply, 20 times a second
//   map    core 0, priority 1   new racing line, in the time that is left
namespace tasks {

static LidarDecoder decoder;
static Driver driver;
static TaskHandle_t linkTask, driveTask, mapTask;

// Holds one scan. A newer one replaces it, so the car never drives by an old scan.
static QueueHandle_t scans;

static void linkLoop(void*) {
  static LidarScan scan;
  while (true) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));  // Sleep until the serial port has something
    while (Serial.available()) {  // usb'den veri geldiği sürece
      const int byte = Serial.read();
      if (byte >= 0 && decoder.push(uint8_t(byte), scan)) xQueueOverwrite(scans, &scan);
    }
  }
}

static void driveLoop(void*) {
  static LidarScan scan;
  uint8_t packet[commandSize];
  while (true) {
    xQueueReceive(scans, &scan, portMAX_DELAY);
    const Command command = driver.drive(scan);
    Serial.write(packet, encodeCommand(packet, scan.sequence, command));
    xTaskNotifyGive(mapTask);
  }
}

static void mapLoop(void*) {
  while (true) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    while (driver.think()) {}
  }
}

inline void start() {
  // Stack sizes in bytes, see tests/stack.cjs
  static StackType_t linkStack[4 * 1024], driveStack[16 * 1024], mapStack[8 * 1024];
  static StaticTask_t linkMemory, driveMemory, mapMemory;
  static StaticQueue_t queueMemory;
  static uint8_t queueStorage[sizeof(LidarScan)];
  scans = xQueueCreateStatic(1, sizeof(LidarScan), queueStorage, &queueMemory);
  // The map task first and the link last: each one may wake the task before it.
  mapTask = xTaskCreateStaticPinnedToCore(mapLoop, "map", sizeof(mapStack), nullptr, 1, mapStack, &mapMemory, 0);
  driveTask = xTaskCreateStaticPinnedToCore(driveLoop, "drive", sizeof(driveStack), nullptr, 2, driveStack, &driveMemory, 1);
  linkTask = xTaskCreateStaticPinnedToCore(linkLoop, "link", sizeof(linkStack), nullptr, 3, linkStack, &linkMemory, 0);
  Serial.onReceive([] { xTaskNotifyGive(linkTask); });
}

}  // namespace tasks
