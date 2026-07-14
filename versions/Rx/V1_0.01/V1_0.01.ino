/*
 * ============================================================
 *  PROJECT   : ESP-NOW Two-Board Wireless Control System
 *  ROLE      : BOARD B (BUTTON TRANSMITTER / JOYSTICK RECEIVER)
 *  VERSION   : TX_0.01
 *  DATE      : 
 * ============================================================
 *
 *  THIS BOARD'S MAC   : 08:3A:F2:AB:A8:E4
 *  PEER (BOARD A) MAC  : 70:4B:CA:69:53:10
 *
 *  WHAT THIS BOARD DOES:
 *  - Reads two pushbuttons (UP = GPIO 27, DOWN = GPIO 26,
 *    both INPUT_PULLUP -> pressed = LOW).
 *  - Sends its button state to Board A CONTINUOUSLY, every
 *    ~50ms, regardless of connection state -- this includes
 *    sending "idle" (0) when released, which is what lets
 *    Board A turn its buzzer off in real time.
 *  - Receives joystick X value from Board A (just logged to
 *    Serial here, not currently used for anything else).
 *  - Status LED (GPIO 2):
 *      SOLID  -> connected to Board A
 *      BLINK  -> searching / not connected
 *
 *  PIN MAP:
 *    GPIO 27  -> UP button (INPUT_PULLUP)
 *    GPIO 26  -> DOWN button (INPUT_PULLUP)
 *    GPIO 2   -> Status LED
 *
 *  PACKET STRUCT (struct_message):
 *    senderId    -> 1 = Board A, 2 = this board (B)
 *    xValue      -> joystick reading (received from A, unused)
 *    buttonState -> 0 = idle, 1 = UP pressed, 2 = DOWN pressed
 *                   (sent to A -> drives buzzer on Board A)
 *
 *  CONNECTION LOGIC:
 *    "Connected" = a packet received from peer within the
 *    last CONNECTION_TIMEOUT (500ms). Both boards send
 *    continuously, so this acts as a heartbeat.
 *
 *  IMPORTANT - DO NOT change this board to "send only on
 *  state change" (edge-triggered) without also adding a
 *  timeout fallback on Board A -- Board A's buzzer relies on
 *  receiving the buttonState=0 "released" packet to turn off.
 *
 *  CHANGE LOG:
 *    TX_0.01 - Initial version. No logic changes needed here;
 *              works as-is with Board A's continuous-buzzer
 *              update (TX_0.01).
 * ============================================================
 */
#include <esp_now.h>
#include <WiFi.h>

// Board A's MAC: 70:4B:CA:69:53:10
uint8_t peerMac[] = {0x70, 0x4B, 0xCA, 0x69, 0x53, 0x10};

const int UP_BUTTON_PIN = 27;
const int DOWN_BUTTON_PIN = 26;
const int LED_PIN = 2;
const unsigned long CONNECTION_TIMEOUT = 500;

typedef struct struct_message {
  uint8_t senderId;
  int xValue;
  uint8_t buttonState;
} struct_message;

struct_message outgoing;
struct_message incoming;

esp_now_peer_info_t peerInfo;
volatile unsigned long lastReceiveTime = 0;

bool wasConnected = false;
uint8_t lastSentButtonState = 255;

unsigned long lastBlinkTime = 0;
bool blinkState = false;
unsigned long lastSearchPrint = 0;

void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {}

void onDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  memcpy(&incoming, incomingData, sizeof(incoming));
  lastReceiveTime = millis();

  if (incoming.senderId == 1) {
    Serial.print("Received X from Board A: ");
    Serial.println(incoming.xValue);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(UP_BUTTON_PIN, INPUT_PULLUP);
  pinMode(DOWN_BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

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

  Serial.print("Board B MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.println("Searching for Board A...");
}

void loop() {
  bool isConnected = (millis() - lastReceiveTime < CONNECTION_TIMEOUT);

  if (isConnected && !wasConnected) {
    Serial.println("Connected to Board A!");
  }
  if (!isConnected && wasConnected) {
    Serial.println("Connection lost. Searching...");
  }
  wasConnected = isConnected;

  bool upPressed = (digitalRead(UP_BUTTON_PIN) == LOW);
  bool downPressed = (digitalRead(DOWN_BUTTON_PIN) == LOW);

  uint8_t currentState = 0;
  if (upPressed) currentState = 1;
  else if (downPressed) currentState = 2;

  outgoing.senderId = 2;
  outgoing.xValue = 0;
  outgoing.buttonState = currentState;
  esp_now_send(peerMac, (uint8_t *)&outgoing, sizeof(outgoing));

  if (currentState != lastSentButtonState) {
    if (currentState == 1) Serial.println("Sending WARNING (UP)");
    else if (currentState == 2) Serial.println("Sending STOP (DOWN)");
    else Serial.println("Released - sending idle");
    lastSentButtonState = currentState;
  }

  if (isConnected) {
    digitalWrite(LED_PIN, HIGH);
    delay(50);
  } else {
    if (millis() - lastBlinkTime >= 300) {
      blinkState = !blinkState;
      digitalWrite(LED_PIN, blinkState ? HIGH : LOW);
      lastBlinkTime = millis();
    }
    if (millis() - lastSearchPrint >= 1000) {
      Serial.println("Waiting for connection... Searching...");
      lastSearchPrint = millis();
    }
    delay(50);
  }
}
