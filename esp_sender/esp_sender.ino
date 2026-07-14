#include <esp_now.h>
#include <WiFi.h>

// Receiver's MAC: 08:3A:F2:AB:A8:E4
uint8_t receiverMac[] = {0x08, 0x3A, 0xF2, 0xAB, 0xA8, 0xE4};

const int JOY_X_PIN = 4;

const int SAMPLES = 5;
int readings[SAMPLES];
int readIndex = 0;
int total = 0;

typedef struct struct_message {
  int xValue;
} struct_message;

struct_message myData;

esp_now_peer_info_t peerInfo;

void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.print("Send status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "OK" : "FAIL");
}

void setup() {
  Serial.begin(115200);
  pinMode(JOY_X_PIN, INPUT);

  for (int i = 0; i < SAMPLES; i++) {
    readings[i] = analogRead(JOY_X_PIN);
    total += readings[i];
  }

  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }

  esp_now_register_send_cb(onDataSent);

  memcpy(peerInfo.peer_addr, receiverMac, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add peer");
    return;
  }

  Serial.print("Sender MAC: ");
  Serial.println(WiFi.macAddress());
}

void loop() {
  total -= readings[readIndex];
  readings[readIndex] = analogRead(JOY_X_PIN);
  total += readings[readIndex];
  readIndex = (readIndex + 1) % SAMPLES;

  myData.xValue = total / SAMPLES;

  esp_err_t result = esp_now_send(receiverMac, (uint8_t *)&myData, sizeof(myData));

  if (result == ESP_OK) {
    Serial.print("Sent X: ");
    Serial.println(myData.xValue);
  } else {
    Serial.println("Send error");
  }

  delay(20);
}
