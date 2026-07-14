/*
 * ============================================================
 *  PROJECT   : ESP-NOW Two-Board Wireless Control System
 *  ROLE      : BOARD A (JOYSTICK TRANSMITTER / ALERT RECEIVER)
 *  VERSION   : TX_0.01
 *  DATE      : 
 * ============================================================
 *
 *  THIS BOARD'S MAC   : 70:4B:CA:69:53:10
 *  PEER (BOARD B) MAC  : 08:3A:F2:AB:A8:E4
 *
 *  WHAT THIS BOARD DOES:
 *  - Reads joystick X-axis (GPIO 34), smooths it (5-sample
 *    moving average), and sends it to Board B every ~20ms
 *    while connected.
 *  - Listens for button-state packets from Board B (UP/DOWN
 *    button presses) and sounds a buzzer (GPIO 25) while
 *    either button is held down. Buzzer turns off the instant
 *    Board B reports "released" (buttonState = 0).
 *  - Status LED (GPIO 2):
 *      SOLID  -> connected to Board B
 *      BLINK  -> searching / not connected
 *  - Beeps buzzer once (150ms) on transition -> connected.
 *
 *  PIN MAP:
 *    GPIO 34  -> Joystick X (analog in)
 *    GPIO 2   -> Status LED
 *    GPIO 25  -> Buzzer
 *
 *  PACKET STRUCT (struct_message):
 *    senderId    -> 1 = this board (A), 2 = Board B
 *    xValue      -> joystick reading (A -> B)
 *    buttonState -> 0 = idle, 1 = UP pressed, 2 = DOWN pressed
 *                   (received from B, drives buzzer here)
 *
 *  CONNECTION LOGIC:
 *    "Connected" = a packet received from peer within the
 *    last CONNECTION_TIMEOUT (500ms). Both boards send
 *    continuously, so this acts as a heartbeat.
 *
 *  KEY VARIABLE TO KNOW:
 *    remoteButtonState (volatile) -> latest button state
 *    received from Board B, updated in onDataRecv(), read
 *    every loop() to drive the buzzer. Buzzer is also gated
 *    on isConnected so it can't get stuck ON if Board B
 *    disappears mid-press.
 *
 *  CHANGE LOG:
 *    TX_0.01 - Initial version. Added continuous buzzer logic
 *              tied to remoteButtonState (ON while held, OFF
 *              on release or disconnect).
 * ============================================================
 */
#include <esp_now.h>
#include <WiFi.h>

// Board B's MAC: 08:3A:F2:AB:A8:E4
uint8_t peerMac[] = {0x08, 0x3A, 0xF2, 0xAB, 0xA8, 0xE4};

const int JOY_X_PIN = 34;
const int LED_PIN = 2;
const int BUZZER_PIN = 25;
const unsigned long CONNECTION_TIMEOUT = 500;

const int SAMPLES = 5;
int readings[SAMPLES];
int readIndex = 0;
int total = 0;

typedef struct struct_message {
  uint8_t senderId;
  int xValue;
  uint8_t buttonState;
} struct_message;

struct_message outgoing;
struct_message incoming;

esp_now_peer_info_t peerInfo;
volatile unsigned long lastReceiveTime = 0;
volatile uint8_t remoteButtonState = 0;  // latest button state from Board B

bool wasConnected = false;

unsigned long lastBlinkTime = 0;
bool blinkState = false;
unsigned long lastSearchPrint = 0;

void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {}

void onDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  memcpy(&incoming, incomingData, sizeof(incoming));
  lastReceiveTime = millis();

  if (incoming.senderId == 2) {
    remoteButtonState = incoming.buttonState;

    if (incoming.buttonState == 1) {
      Serial.println("!! WARNING SIGNAL RECEIVED (UP) !!");
    } else if (incoming.buttonState == 2) {
      Serial.println(">> STOP SIGNAL RECEIVED (DOWN) <<");
    }
  }
}

void beepConnected() {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(150);
  digitalWrite(BUZZER_PIN, LOW);
}

void setup() {
  Serial.begin(115200);
  pinMode(JOY_X_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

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
  esp_now_register_recv_cb(onDataRecv);

  memcpy(peerInfo.peer_addr, peerMac, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add peer");
    return;
  }

  Serial.print("Board A MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.println("Searching for Board B...");
}

void loop() {
  bool isConnected = (millis() - lastReceiveTime < CONNECTION_TIMEOUT);

  // Connection state transition -> beep once
  if (isConnected && !wasConnected) {
    Serial.println("Connected to Board B!");
    digitalWrite(LED_PIN, HIGH);
    beepConnected();
  }
  if (!isConnected && wasConnected) {
    Serial.println("Connection lost. Searching...");
  }
  wasConnected = isConnected;

  // Buzzer follows Board B's button state continuously.
  // Only trust it while actually connected, so a stale state
  // doesn't leave the buzzer stuck on after Board B disappears.
  if (isConnected && (remoteButtonState == 1 || remoteButtonState == 2)) {
    digitalWrite(BUZZER_PIN, HIGH);
  } else {
    digitalWrite(BUZZER_PIN, LOW);
  }

  if (isConnected) {
    // Solid LED, send joystick data
    digitalWrite(LED_PIN, HIGH);

    total -= readings[readIndex];
    readings[readIndex] = analogRead(JOY_X_PIN);
    total += readings[readIndex];
    readIndex = (readIndex + 1) % SAMPLES;

    outgoing.senderId = 1;
    outgoing.xValue = total / SAMPLES;
    outgoing.buttonState = 0;

    esp_now_send(peerMac, (uint8_t *)&outgoing, sizeof(outgoing));

    Serial.print("Sent X: ");
    Serial.println(outgoing.xValue);

    delay(20);
  } else {
    // Blink LED while searching
    if (millis() - lastBlinkTime >= 300) {
      blinkState = !blinkState;
      digitalWrite(LED_PIN, blinkState ? HIGH : LOW);
      lastBlinkTime = millis();
    }

    // Print "Searching..." periodically, not every loop
    if (millis() - lastSearchPrint >= 1000) {
      Serial.println("Waiting for connection... Searching...");
      lastSearchPrint = millis();
    }

    // Still send periodically so Board B can detect us too
    outgoing.senderId = 1;
    outgoing.xValue = 0;
    outgoing.buttonState = 0;
    esp_now_send(peerMac, (uint8_t *)&outgoing, sizeof(outgoing));

    delay(50);
  }
}
