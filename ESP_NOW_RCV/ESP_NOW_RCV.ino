/*********
  Monitor ESP32 - receives telemetry from the traffic lights over ESP-NOW and
  forwards it to the PC (HMI) over serial.

  The monitor needs no settings: it prints whatever any light sends it. The lights 
  send to the address in MonitorMAC in Communication.cpp; the monitor prints its 
  own MAC every 10 s as # monitor: MAC ....

  Output: ONE line per received packet, nothing else (no blank lines, no art):

    $,ms,light,status,color,arrN,arrE,arrS,arrW,depN,depE,depS,depW,recv,exp,mon_ms
    color   8-bit color byte, decimal (bit3 DIR, bit2 RED, bit1 YELLOW, bit0 GREEN, bit4 event firmware)
    ms      light's millis() when it built the packet
    light   light 0 = southern light, 1 = northern light
    status  8-bit status byte, decimal (bit7 NS sec arr ... bit0 EW pri arr)
    arr/dep*  raw ToF distance in mm, 65535 = sensor FAIL, 8000 = nothing in range
    recv    packets the light has received from its neighbours (-1 = none yet)
    exp     packets its neighbours say they sent it
    mon_ms  the MONITOR's millis() when the packet arrived (one clock for all
            lights; the HMI and parser use it to time hand-offs)

  Lines starting with '#' are monitor diagnostics, not telemetry.

  Based on Rui Santos & Sara Santos - Random Nerd Tutorials
  https://RandomNerdTutorials.com/esp-now-one-to-many-esp32-esp8266/
  Original notice: Permission is hereby granted, free of charge, to any person
  obtaining a copy of this software and associated documentation files.
  The above copyright notice and this permission notice shall be included in
  all copies or substantial portions of the Software.
*********/
#include <esp_now.h>
#include <WiFi.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// false = old behaviour: the chip does not reset when its supply dips.
// true  = the chip resets cleanly on a dip (the HMI then sees a gap).
const bool BROWNOUT_DETECTOR_ENABLED = false;

// Layout must match raw_data_struct in the lights' Communication function block
// (member names there differ, but order and types must be identical).
typedef struct raw_data_struct {
  unsigned long time = 0;
  uint8_t light_number;
  uint8_t light_status = 0;
  uint8_t light_color = 0;
  uint64_t RAW_DATA_DEP;
  uint64_t RAW_DATA_ARR;
  int packetsRecieved = 0;
  int packetsExpected = 0;
} raw_data_struct;

// What goes through the queue: the packet plus the monitor's arrival time.
typedef struct {
  raw_data_struct pkt;
  uint32_t rx_ms;
} rx_item_t;

// Packets are copied into this queue by the ESP-NOW callback and printed from loop(),
// so a packet is never overwritten before it has been printed.
static QueueHandle_t rxQueue = nullptr;
static const int QUEUE_DEPTH = 32;

volatile uint32_t droppedPackets = 0;    // queue was full
volatile uint32_t badLengthPackets = 0;  // wrong size (struct mismatch with the lights)

// Runs in the Wi-Fi task: copy the packet and get out. No printing here.
void storePacket(const uint8_t *incomingData, int len) {
  if (len != (int)sizeof(raw_data_struct)) {
    badLengthPackets++;
    return;
  }
  rx_item_t item;
  item.rx_ms = millis();                 // stamp on arrival, before any queueing/printing delay
  memcpy(&item.pkt, incomingData, sizeof(item.pkt));
  if (xQueueSend(rxQueue, &item, 0) != pdTRUE) {
    droppedPackets++;
  }
}

// The callback's first argument changed in version 3 of the ESP32 Arduino core.
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void OnDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len) { storePacket(incomingData, len); }
#else
void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) { storePacket(incomingData, len); }
#endif

// Pull one 16-bit field out of a packed 64-bit value (N is MSB, W is LSB).
static inline unsigned field16(uint64_t packed, int shift) {
  return (unsigned)((packed >> shift) & 0xFFFF);
}

void printPacket(const raw_data_struct &p, uint32_t rx_ms) {
  char line[208];
  snprintf(line, sizeof(line),
           "$,%lu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%lu",
           p.time,
           (unsigned)p.light_number,
           (unsigned)p.light_status,
           (unsigned)p.light_color,
           field16(p.RAW_DATA_ARR, 48), field16(p.RAW_DATA_ARR, 32),
           field16(p.RAW_DATA_ARR, 16), field16(p.RAW_DATA_ARR, 0),
           field16(p.RAW_DATA_DEP, 48), field16(p.RAW_DATA_DEP, 32),
           field16(p.RAW_DATA_DEP, 16), field16(p.RAW_DATA_DEP, 0),
           p.packetsRecieved, p.packetsExpected, (unsigned long)rx_ms);
  Serial.println(line);
}

void setup() {
  Serial.begin(115200);

  if (!BROWNOUT_DETECTOR_ENABLED) WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  rxQueue = xQueueCreate(QUEUE_DEPTH, sizeof(rx_item_t));
  if (rxQueue == nullptr) {
    Serial.println("# monitor: queue allocation failed");
    return;
  }

  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("# monitor: error initializing ESP-NOW");
    return;
  }

  esp_now_register_recv_cb(OnDataRecv);
}

void loop() {
  if (rxQueue == nullptr) {
    delay(1000);
    return;
  }

  // Block until a packet arrives (or 100 ms passes), then print everything waiting.
  rx_item_t item;
  if (xQueueReceive(rxQueue, &item, pdMS_TO_TICKS(100)) == pdTRUE) {
    do {
      printPacket(item.pkt, item.rx_ms);
    } while (xQueueReceive(rxQueue, &item, 0) == pdTRUE);
  }

  // Print this board's MAC now and then, for MonitorMAC in Communication.cpp
  static uint32_t lastMacPrint = 0;
  if (millis() - lastMacPrint >= 10000 || lastMacPrint == 0) {
    lastMacPrint = millis() | 1;
    Serial.print("# monitor: MAC ");
    Serial.println(WiFi.macAddress());
  }

  // Report monitor-side problems only when the counts change.
  static uint32_t lastDropped = 0, lastBadLen = 0;
  if (droppedPackets != lastDropped || badLengthPackets != lastBadLen) {
    lastDropped = droppedPackets;
    lastBadLen = badLengthPackets;
    Serial.printf("# monitor: dropped=%lu badlen=%lu\n",
                  (unsigned long)lastDropped, (unsigned long)lastBadLen);
  }
}
