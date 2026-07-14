/*
 * ============================================================
 *  PROJECT   : ESP-NOW Two-Board Wireless Control System
 *  ROLE      : BOARD A (JOYSTICK TRANSMITTER / ALERT RECEIVER)
 *  VERSION   : TX_0.05 (movement thresholds tuned to real hardware)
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
 *  - 0.96" OLED (SSD1306, I2C, GPIO21=SDA, GPIO22=SCL) shows
 *    a 3-zone dashboard:
 *
 *      TOP BAR    : connection dot, RSSI signal bars,
 *                   "A<->B" link symbol (only when connected),
 *                   or "SEARCHING" text when not connected.
 *      MIDDLE     : normal mode -> up/down movement indicator
 *                   (no raw numbers shown to the operator,
 *                   just NEUTRAL / MOVING UP / MOVING DOWN).
 *                   alert mode -> full-invert WARNING/STOP
 *                   screen when Board B reports a button press.
 *      BOTTOM BAR : battery icon + percentage. Blinks/inverts
 *                   when battery is critically low.
 *
 *    OLED redraws on a throttled timer (150ms), NOT every
 *    loop iteration, so it doesn't slow down the 20ms send loop.
 *
 *  PIN MAP:
 *    GPIO 34  -> Joystick X (analog in)
 *    GPIO 2   -> Status LED
 *    GPIO 25  -> Buzzer
 *    GPIO 21  -> OLED SDA
 *    GPIO 22  -> OLED SCL
 *    GPIO 35  -> Battery voltage divider midpoint (ADC1 pin)
 *
 *  PACKET STRUCT (struct_message):
 *    senderId    -> 1 = this board (A), 2 = Board B
 *    xValue      -> joystick reading (A -> B)
 *    buttonState -> 0 = idle, 1 = UP pressed, 2 = DOWN pressed
 *                   (received from B, drives buzzer + alert
 *                   screen here)
 *
 *  CONNECTION LOGIC:
 *    "Connected" = a packet received from peer within the
 *    last CONNECTION_TIMEOUT (500ms). Both boards send
 *    continuously, so this acts as a heartbeat.
 *
 *  MOVEMENT INDICATOR:
 *    Raw joystick value is compared against explicit up/down
 *    thresholds (not a center +/- deadzone). Based on real
 *    Serial log data, this joystick idles around 2884-2897,
 *    NOT the 12-bit-ADC-midpoint assumption of 2048 used in
 *    earlier versions.
 *      xValue > JOY_UP_THRESHOLD (3000)   -> MOVING UP
 *      xValue < JOY_DOWN_THRESHOLD (2780) -> MOVING DOWN
 *      otherwise                          -> NEUTRAL
 *    JOY_DOWN_THRESHOLD (2780) is a starting guess, roughly
 *    symmetric below the idle band -- test pushing the
 *    joystick the other direction and adjust this to match
 *    what you actually see on Serial.
 *
 *  BATTERY MONITORING:
 *    Uses a resistor divider (assumed R1=R2=100k, i.e. a 2:1
 *    divider) into GPIO 35 (an ADC1 pin -- ADC2 pins are NOT
 *    reliable while WiFi/ESP-NOW is active, do not move this
 *    to an ADC2 pin). Raw ADC -> divider-scaled voltage ->
 *    battery voltage -> percentage via linear map between
 *    BATTERY_EMPTY_V and BATTERY_FULL_V. This is an
 *    approximation -- LiPo discharge curves are not linear.
 *    Replace mapBatteryPercent() with a lookup table later if
 *    you want a more accurate curve.
 *
 *  RSSI / SIGNAL BARS:
 *    ESP32 Arduino core 2.0.x's ESP-NOW callback doesn't expose
 *    RSSI directly (that needs core 3.x). Instead, WiFi is put
 *    into promiscuous mode alongside ESP-NOW (this doesn't
 *    interfere with normal send/receive), and
 *    promiscuousRxCallback() sniffs raw 802.11 frames, keeping
 *    only the RSSI from frames whose source MAC matches Board
 *    B. Mapped to a 0-4 bar count using approximate dBm
 *    thresholds -- calibrate these once you have real
 *    hardware/enclosure/range data. If you later upgrade to
 *    core 3.x, this can be replaced with the simpler
 *    esp_now_recv_info_t approach built into the callback.
 *
 *  KEY VARIABLES TO KNOW:
 *    remoteButtonState (volatile) -> latest button state
 *    received from Board B, drives buzzer + alert screen.
 *    lastRssi (volatile)          -> latest RSSI in dBm from
 *    the last received packet, drives signal bars.
 *
 *  CHANGE LOG:
 *    TX_0.01 - Initial version. Continuous buzzer logic tied
 *              to remoteButtonState (ON while held, OFF on
 *              release or disconnect).
 *    TX_0.02 - Added SSD1306 0.96" OLED dashboard (status,
 *              joystick bar graph, remote alert display).
 *    TX_0.03 - Reworked dashboard into 3 fixed zones (top /
 *              middle / bottom bars). Added RSSI-based signal
 *              bars, A<->B link symbol, up/down movement
 *              indicator (replacing raw joystick number), and
 *              battery percentage with low-battery blink.
 *    TX_0.04 - Fixed compile error on ESP32 Arduino core 2.0.x:
 *              esp_now_recv_info_t / RSSI-in-callback is a
 *              core 3.x-only API. Reverted onDataRecv() to the
 *              standard core 2.0.x signature and replaced RSSI
 *              capture with a promiscuous-mode sniffer
 *              (promiscuousRxCallback) that filters frames by
 *              Board B's MAC address. No other behavior changed.
 *    TX_0.05 - Replaced JOY_CENTER/JOY_DEADZONE with explicit
 *              JOY_UP_THRESHOLD (3000) and JOY_DOWN_THRESHOLD
 *              (2780), based on real Serial log data showing
 *              this joystick idles around 2884-2897, not the
 *              2048 midpoint originally assumed.
 * ============================================================
 */

#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "esp_wifi.h"

// NOTE ON RSSI (read this if you change ESP32 core versions):
// ESP32 Arduino core 2.0.x's ESP-NOW receive callback does NOT
// expose RSSI (that only arrived with esp_now_recv_info_t in
// core 3.x / IDF 5.x). To get RSSI on core 2.0.x, we instead
// put WiFi into promiscuous mode alongside ESP-NOW and sniff
// raw 802.11 frames, picking out the ones whose source MAC
// matches Board B and reading rx_ctrl.rssi from those. This is
// a standard, widely-used workaround for this exact core
// limitation. If you ever upgrade to core 3.x, this whole
// promiscuous block can be deleted and replaced with the
// esp_now_recv_info_t approach instead.

// ================= OLED CONFIG =================
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3C  // common address for 0.96" SSD1306; check yours if screen stays blank
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

unsigned long lastDisplayUpdate = 0;
const unsigned long DISPLAY_INTERVAL = 150; // ms, keeps OLED from slowing down the 20ms send loop

// ================= ESP-NOW CONFIG =================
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
volatile int8_t lastRssi = -100;         // latest RSSI (dBm) from Board B's packets

bool wasConnected = false;

unsigned long lastBlinkTime = 0;
bool blinkState = false;
unsigned long lastSearchPrint = 0;

// ================= MOVEMENT / THRESHOLD CONFIG =================
// Real idle readings from Serial log sit around 2884-2897 --
// NOT the 2048 midpoint originally assumed. Thresholds below
// are set relative to that. JOY_DOWN_THRESHOLD is a starting
// guess -- adjust once you've tested pushing the joystick down.
const int JOY_UP_THRESHOLD = 3000;
const int JOY_DOWN_THRESHOLD = 2780;

enum MovementState { MOVE_NEUTRAL, MOVE_UP, MOVE_DOWN };
MovementState currentMovement = MOVE_NEUTRAL;

// ================= BATTERY CONFIG =================
const int BATTERY_PIN = 35;              // ADC1 pin -- do NOT use an ADC2 pin, unreliable with WiFi active
const float DIVIDER_RATIO = 2.0;         // R1=R2=100k -> ADC sees half the battery voltage
const float ADC_REF_VOLTAGE = 3.3;
const int ADC_MAX_VALUE = 4095;
const float BATTERY_FULL_V = 4.2;
const float BATTERY_EMPTY_V = 3.0;
const int BATTERY_CRITICAL_PERCENT = 20; // below this, bottom bar blinks/inverts

unsigned long lastBatteryRead = 0;
const unsigned long BATTERY_READ_INTERVAL = 5000; // read every 5s, no need for more
float batteryPercent = 100.0;

unsigned long lastBatteryBlink = 0;
bool batteryBlinkState = false;
const unsigned long BATTERY_BLINK_INTERVAL = 400;

// ================= FUNCTION DECLARATIONS =================
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status);
void onDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len);
void promiscuousRxCallback(void *buf, wifi_promiscuous_pkt_type_t type);
void beepConnected();
void updateMovementState(int xValue);
void readBattery();
float mapBatteryPercent(float voltage);
int rssiToBars(int8_t rssi);
void updateDisplay(bool isConnected);
void drawTopBar(bool isConnected, int bars);
void drawMiddleNormal();
void drawMiddleAlert();
void drawBottomBar();

// ============================================================
//  SETUP
// ============================================================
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

  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println("OLED init failed - check wiring/address");
  } else {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(10, 25);
    display.println("Board A - TX_0.03");
    display.display();
    delay(1000);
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

  // Promiscuous mode runs alongside ESP-NOW just fine -- this
  // is only used to sniff RSSI off Board B's frames, it doesn't
  // interfere with normal ESP-NOW send/receive.
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_promiscuous_rx_cb(&promiscuousRxCallback);

  Serial.print("Board A MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.println("Searching for Board B...");

  readBattery(); // get an initial reading before the first display draw
}

// ============================================================
//  ESP-NOW CALLBACKS
// ============================================================
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {}

void onDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  memcpy(&incoming, incomingData, sizeof(incoming));
  lastReceiveTime = millis();
  // RSSI is NOT captured here on core 2.0.x -- see
  // promiscuousRxCallback() below, which handles that instead.

  if (incoming.senderId == 2) {
    remoteButtonState = incoming.buttonState;

    if (incoming.buttonState == 1) {
      Serial.println("!! WARNING SIGNAL RECEIVED (UP) !!");
    } else if (incoming.buttonState == 2) {
      Serial.println(">> STOP SIGNAL RECEIVED (DOWN) <<");
    }
  }
}

// ============================================================
//  RSSI SNIFFER (core 2.0.x workaround -- see note at top of file)
//  Filters raw 802.11 frames for ones whose source MAC (addr2,
//  found at a fixed offset in the header) matches Board B, and
//  reads the RSSI the WiFi radio measured for that frame.
// ============================================================
void promiscuousRxCallback(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT && type != WIFI_PKT_DATA) return;

  wifi_promiscuous_pkt_t *pkt = (wifi_promiscuous_pkt_t *)buf;
  const uint8_t *payload = pkt->payload;

  // addr2 (source MAC) sits at byte offset 10 in the 802.11
  // MAC header for both management and standard data frames.
  const uint8_t *srcMac = payload + 10;

  if (memcmp(srcMac, peerMac, 6) == 0) {
    lastRssi = pkt->rx_ctrl.rssi;
  }
}

void beepConnected() {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(150);
  digitalWrite(BUZZER_PIN, LOW);
}

// ============================================================
//  MOVEMENT STATE (replaces raw numeric display for the user)
// ============================================================
void updateMovementState(int xValue) {
  if (xValue > JOY_UP_THRESHOLD) {
    currentMovement = MOVE_UP;
  } else if (xValue < JOY_DOWN_THRESHOLD) {
    currentMovement = MOVE_DOWN;
  } else {
    currentMovement = MOVE_NEUTRAL;
  }
}

// ============================================================
//  BATTERY READING
// ============================================================
void readBattery() {
  int raw = analogRead(BATTERY_PIN);
  float vAdc = (raw / (float)ADC_MAX_VALUE) * ADC_REF_VOLTAGE;
  float vBattery = vAdc * DIVIDER_RATIO;
  batteryPercent = mapBatteryPercent(vBattery);
}

float mapBatteryPercent(float voltage) {
  float pct = (voltage - BATTERY_EMPTY_V) / (BATTERY_FULL_V - BATTERY_EMPTY_V) * 100.0;
  if (pct > 100.0) pct = 100.0;
  if (pct < 0.0) pct = 0.0;
  return pct;
}

// ============================================================
//  RSSI -> SIGNAL BAR COUNT
//  Approximate thresholds -- calibrate once you have real
//  hardware/enclosure/range data.
// ============================================================
int rssiToBars(int8_t rssi) {
  if (rssi >= -50) return 4;
  if (rssi >= -60) return 3;
  if (rssi >= -70) return 2;
  if (rssi >= -80) return 1;
  return 0;
}

// ============================================================
//  DISPLAY DRAWING
// ============================================================
void updateDisplay(bool isConnected) {
  display.clearDisplay();

  int bars = isConnected ? rssiToBars(lastRssi) : 0;
  drawTopBar(isConnected, bars);

  // Alert screen takes over the middle area whenever Board B
  // reports UP or DOWN, and we're actually connected (a stale
  // remoteButtonState shouldn't trigger this after disconnect).
  bool alertActive = isConnected && (remoteButtonState == 1 || remoteButtonState == 2);

  if (alertActive) {
    drawMiddleAlert();
  } else {
    drawMiddleNormal();
  }

  drawBottomBar();

  display.display();
}

void drawTopBar(bool isConnected, int bars) {
  // Connection dot: filled = connected, hollow = searching
  if (isConnected) {
    display.fillCircle(6, 6, 3, SSD1306_WHITE);
  } else {
    display.drawCircle(6, 6, 3, SSD1306_WHITE);
  }

  // Signal bars (4 bars, increasing height), grayed out via
  // "not drawn" when below current bar count -- on a 1-bit
  // OLED there's no gray, so unlit bars are simply omitted.
  int barX = 14;
  int barBaseY = 10;
  int barHeights[4] = {2, 4, 6, 8};
  for (int i = 0; i < 4; i++) {
    if (i < bars) {
      display.fillRect(barX + (i * 3), barBaseY - barHeights[i], 2, barHeights[i], SSD1306_WHITE);
    }
  }

  // Right-aligned link status
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  if (isConnected) {
    display.setCursor(88, 0);
    display.print("A<->B");
  } else {
    display.setCursor(70, 0);
    display.print("SEARCHING");
  }

  display.drawLine(0, 11, SCREEN_WIDTH, 11, SSD1306_WHITE);
}

void drawMiddleNormal() {
  int centerX = SCREEN_WIDTH / 2;
  int midTop = 14;
  int midBottom = 50;

  // faint vertical track
  display.drawLine(centerX, midTop, centerX, midBottom, SSD1306_WHITE);

  display.setTextSize(1);

  if (currentMovement == MOVE_UP) {
    // upward arrow
    display.fillTriangle(centerX, midTop + 2, centerX - 8, midTop + 14, centerX + 8, midTop + 14, SSD1306_WHITE);
    display.fillRect(centerX - 3, midTop + 14, 6, 10, SSD1306_WHITE);
    display.setCursor(centerX - 24, midBottom + 2);
    display.print("MOVING UP");
  } else if (currentMovement == MOVE_DOWN) {
    // downward arrow
    display.fillRect(centerX - 3, midTop + 4, 6, 10, SSD1306_WHITE);
    display.fillTriangle(centerX, midBottom - 2, centerX - 8, midBottom - 14, centerX + 8, midBottom - 14, SSD1306_WHITE);
    display.setCursor(centerX - 28, midBottom + 2);
    display.print("MOVING DOWN");
  } else {
    // neutral: small centered dot
    display.fillCircle(centerX, (midTop + midBottom) / 2, 3, SSD1306_WHITE);
    display.setCursor(centerX - 20, midBottom + 2);
    display.print("NEUTRAL");
  }
}

void drawMiddleAlert() {
  // Full-invert block for the middle zone: white background,
  // black text -- makes the alert impossible to miss, and
  // stays in sync with the buzzer being active.
  display.fillRect(0, 12, SCREEN_WIDTH, 38, SSD1306_WHITE);

  display.setTextColor(SSD1306_BLACK);
  display.setTextSize(1);

  if (remoteButtonState == 1) {
    display.setCursor(30, 22);
    display.print("! WARNING !");
    display.setCursor(28, 34);
    display.print("UP PRESSED");
  } else if (remoteButtonState == 2) {
    display.setCursor(38, 22);
    display.print(">> STOP <<");
    display.setCursor(24, 34);
    display.print("DOWN PRESSED");
  }

  display.setTextColor(SSD1306_WHITE); // restore for anything drawn after this
}

void drawBottomBar() {
  int barY = 54;
  display.drawLine(0, 52, SCREEN_WIDTH, 52, SSD1306_WHITE);

  bool isCritical = batteryPercent < BATTERY_CRITICAL_PERCENT;

  // Toggle blink state on its own timer, independent of the
  // main display refresh, so the blink rate stays consistent.
  if (millis() - lastBatteryBlink >= BATTERY_BLINK_INTERVAL) {
    batteryBlinkState = !batteryBlinkState;
    lastBatteryBlink = millis();
  }

  bool skipDraw = isCritical && !batteryBlinkState; // blink OFF phase, skip drawing to create the blink effect

  if (!skipDraw) {
    // battery outline
    display.drawRect(4, barY, 16, 8, SSD1306_WHITE);
    display.fillRect(20, barY + 2, 2, 4, SSD1306_WHITE); // terminal nub

    // fill level proportional to percentage
    int fillWidth = (int)((batteryPercent / 100.0) * 14);
    if (fillWidth > 0) {
      display.fillRect(5, barY + 1, fillWidth, 6, SSD1306_WHITE);
    }

    display.setTextSize(1);
    display.setCursor(26, barY);
    display.print((int)batteryPercent);
    display.print("%");
  }
}

// ============================================================
//  MAIN LOOP
// ============================================================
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
  // Gated on isConnected so a stale state can't leave the
  // buzzer stuck on after Board B disappears.
  if (isConnected && (remoteButtonState == 1 || remoteButtonState == 2)) {
    digitalWrite(BUZZER_PIN, HIGH);
  } else {
    digitalWrite(BUZZER_PIN, LOW);
  }

  // Periodic battery read -- no need to do this every loop
  if (millis() - lastBatteryRead >= BATTERY_READ_INTERVAL) {
    readBattery();
    lastBatteryRead = millis();
  }

  if (isConnected) {
    // Solid LED, send joystick data
    digitalWrite(LED_PIN, HIGH);

    total -= readings[readIndex];
    readings[readIndex] = analogRead(JOY_X_PIN);
    total += readings[readIndex];
    readIndex = (readIndex + 1) % SAMPLES;

    int smoothedX = total / SAMPLES;
    updateMovementState(smoothedX);

    outgoing.senderId = 1;
    outgoing.xValue = smoothedX;
    outgoing.buttonState = 0;

    esp_now_send(peerMac, (uint8_t *)&outgoing, sizeof(outgoing));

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

    currentMovement = MOVE_NEUTRAL;

    // Still send periodically so Board B can detect us too
    outgoing.senderId = 1;
    outgoing.xValue = 0;
    outgoing.buttonState = 0;
    esp_now_send(peerMac, (uint8_t *)&outgoing, sizeof(outgoing));

    delay(50);
  }

  // Throttled OLED refresh -- independent of the send-loop timing
  if (millis() - lastDisplayUpdate >= DISPLAY_INTERVAL) {
    updateDisplay(isConnected);
    lastDisplayUpdate = millis();
  }
}

/*
 *C:\Users\Sriva\AppData\Local\Temp\.arduinoIDE-unsaved202664-15204-1s5knte.88jv\sketch_jul4a\sketch_jul4a.ino:188:23: error: 'esp_now_recv_info_t' does not name a type; did you mean 'esp_now_peer_info_t'?
 void onDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len);
                       ^~~~~~~~~~~~~~~~~~~
                       esp_now_peer_info_t
C:\Users\Sriva\AppData\Local\Temp\.arduinoIDE-unsaved202664-15204-1s5knte.88jv\sketch_jul4a\sketch_jul4a.ino: In function 'void setup()':
C:\Users\Sriva\AppData\Local\Temp\.arduinoIDE-unsaved202664-15204-1s5knte.88jv\sketch_jul4a\sketch_jul4a.ino:236:28: error: invalid conversion from 'void (*)(const int*, const uint8_t*, int)' {aka 'void (*)(const int*, const unsigned char*, int)'} to 'esp_now_recv_cb_t' {aka 'void (*)(const unsigned char*, const unsigned char*, int)'} [-fpermissive]
   esp_now_register_recv_cb(onDataRecv);
                            ^~~~~~~~~~
In file included from C:\Users\Sriva\AppData\Local\Temp\.arduinoIDE-unsaved202664-15204-1s5knte.88jv\sketch_jul4a\sketch_jul4a.ino:108:
C:\Users\Sriva\AppData\Local\Arduino15\packages\esp32\hardware\esp32\2.0.17/tools/sdk/esp32/include/esp_wifi/include/esp_now.h:136:54: note:   initializing argument 1 of 'esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t)'
 esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb);
                                    ~~~~~~~~~~~~~~~~~~^~
C:\Users\Sriva\AppData\Local\Temp\.arduinoIDE-unsaved202664-15204-1s5knte.88jv\sketch_jul4a\sketch_jul4a.ino: At global scope:
C:\Users\Sriva\AppData\Local\Temp\.arduinoIDE-unsaved202664-15204-1s5knte.88jv\sketch_jul4a\sketch_jul4a.ino:259:23: error: 'esp_now_recv_info_t' does not name a type; did you mean 'esp_now_peer_info_t'?
 void onDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) {
                       ^~~~~~~~~~~~~~~~~~~
                       esp_now_peer_info_t
C:\Users\Sriva\AppData\Local\Temp\.arduinoIDE-unsaved202664-15204-1s5knte.88jv\sketch_jul4a\sketch_jul4a.ino: In function 'void onDataRecv(const int*, const uint8_t*, int)':
C:\Users\Sriva\AppData\Local\Temp\.arduinoIDE-unsaved202664-15204-1s5knte.88jv\sketch_jul4a\sketch_jul4a.ino:265:42: error: request for member 'rx_ctrl' in '* recv_info', which is of non-class type 'const int'
   if (recv_info != nullptr && recv_info->rx_ctrl != nullptr) {
                                          ^~~~~~~
C:\Users\Sriva\AppData\Local\Temp\.arduinoIDE-unsaved202664-15204-1s5knte.88jv\sketch_jul4a\sketch_jul4a.ino:266:27: error: request for member 'rx_ctrl' in '* recv_info', which is of non-class type 'const int'
     lastRssi = recv_info->rx_ctrl->rssi;
                           ^~~~~~~
exit status 1
Compilation error: 'esp_now_recv_info_t' does not name a type; did you mean 'esp_now_peer_info_t'?
*/
