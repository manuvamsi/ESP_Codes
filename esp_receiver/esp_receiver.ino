#include <esp_now.h>
#include <WiFi.h>

typedef struct struct_message {
  int xValue;
} struct_message;

struct_message receivedData;

void onDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  memcpy(&receivedData, incomingData, sizeof(receivedData));
  Serial.print("Received X: ");
  Serial.println(receivedData.xValue);
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }

  esp_now_register_recv_cb(onDataRecv);
}

void loop() {
  // nothing needed here, callback handles it
}
