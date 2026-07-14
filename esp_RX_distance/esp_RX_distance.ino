/*
-30 to -50 dBm: excellent, very close range.
-50 to -70 dBm: good, reliable mid-range.
-70 to -85 dBm: weak, may start dropping packets.
Below -85 dBm: very weak, expect frequent send failures/timeouts.
*/

#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>

typedef struct struct_message {
  int xValue;
} struct_message;

struct_message receivedData;

volatile int lastRssi = 0;

// Promiscuous sniffer callback — catches RSSI of incoming packets
void wifiSnifferCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  wifi_promiscuous_pkt_t *pkt = (wifi_promiscuous_pkt_t *)buf;
  lastRssi = pkt->rx_ctrl.rssi;
}

void onDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  memcpy(&receivedData, incomingData, sizeof(receivedData));
  Serial.print("Received X: ");
  Serial.print(receivedData.xValue);
  Serial.print("  |  RSSI: ");
  Serial.print(lastRssi);
  Serial.println(" dBm");
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }

  esp_now_register_recv_cb(onDataRecv);

  // Enable promiscuous mode just to capture RSSI alongside ESP-NOW
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_promiscuous_rx_cb(wifiSnifferCb);
}

void loop() {
  // nothing needed here, callbacks handle it
}
