/*
 * ============================================================
 *  PROJECT   : ESP-NOW Two-Board Wireless Control System
 *  ROLE      : BOARD B (STEPPER MOTOR RECEIVER / BUTTON TRANSMITTER)
 *  VERSION   : RX_0.01 (joystick -> stepper motion, non-blocking)
 *  DATE      :
 * ============================================================
 *
 *  THIS BOARD'S MAC   : 08:3A:F2:AB:A8:E4
 *  PEER (BOARD A) MAC  : 70:4B:CA:69:53:10
 *
 *  WHAT THIS BOARD DOES:
 *  - Receives Board A's smoothed joystick xValue over ESP-NOW
 *    every ~20ms while connected.
 *  - Converts that xValue into a movement state using the SAME
 *    thresholds Board A uses for its own display (kept in sync
 *    on purpose -- if you retune one side, retune both):
 *      xValue > JOY_UP_THRESHOLD (3000)   -> MOVE_UP
 *      xValue < JOY_DOWN_THRESHOLD (2780) -> MOVE_DOWN
 *      otherwise                          -> MOVE_NEUTRAL
 *  - Drives an A4988-controlled bipolar stepper motor:
 *      MOVE_UP     -> continuous rotation, direction = CW
 *      MOVE_DOWN   -> continuous rotation, direction = CCW
 *      MOVE_NEUTRAL/ disconnected -> motor stops (no stepping)
 *    Stepping is done with a non-blocking micros() pulse
 *    generator (NOT delayMicroseconds/delay), so it never
 *    blocks ESP-NOW receive handling or button reads.
 *  - Reads two local push buttons (UP / DOWN), debounces them,
 *    and continuously sends the resulting buttonState to
 *    Board A. Board A uses this to drive its buzzer + full
 *    screen WARNING/STOP alert.
 *  - Status LED (GPIO 2):
 *      SOLID -> connected to Board A
 *      BLINK -> searching / not connected
 *
 *  PIN MAP:
 *    GPIO 4   -> A4988 STEP
 *    GPIO 5   -> A4988 DIR
 *    GPIO 21  -> A4988 ENABLE (active LOW = enabled)
 *    GPIO 32  -> UP button    (INPUT_PULLUP, pressed = LOW)
 *    GPIO 33  -> DOWN button  (INPUT_PULLUP, pressed = LOW)
 *    GPIO 2   -> Status LED
 *
 *  PACKET STRUCT (struct_message) -- identical layout to Board A:
 *    senderId    -> 1 = Board A, 2 = this board (B)
 *    xValue      -> joystick reading (received FROM A, drives motor)
 *    buttonState -> 0 = idle, 1 = UP pressed, 2 = DOWN pressed
 *                   (SENT to A, drives its buzzer + alert screen)
 *
 *  CONNECTION LOGIC:
 *    Same as Board A -- "connected" = a packet received from the
 *    peer within the last CONNECTION_TIMEOUT (500ms). This board
 *    also sends continuously so Board A's heartbeat works too.
 *
 *  MOTOR SAFETY:
 *    If the link to Board A drops, currentMovement is forced to
 *    MOVE_NEUTRAL every loop (not just on the next stale packet),
 *    so the motor stops immediately rather than continuing to
 *    spin on the last-known direction. The A4988 ENABLE pin is
 *    also driven HIGH (disabled) while disconnected, cutting
 *    coil current entirely. While connected but neutral, the
 *    driver stays enabled for holding torque -- change ENA
 *    handling in updateStepper() if you'd rather it free-wheel.
 *
 *  STEP TIMING:
 *    'stepPulseUs' is the HALF-period in microseconds (time the
 *    STEP pin stays HIGH, and again LOW) -- same meaning as the
 *    'frequency' variable in the original blocking stepper test
 *    sketch, just applied non-blockingly via micros().
 *    MS1/MS2/MS3 left floating -> full-step mode (200 steps/rev),
 *    same as the original stepper test sketch.
 *
 *  POWER-UP / IDLE BEHAVIOR:
 *    currentMovement defaults to MOVE_NEUTRAL and only ever
 *    changes inside onDataRecv() when an actual packet arrives
 *    from Board A -- so on boot, and any time no joystick data
 *    is coming in, the motor simply does not step. There is no
 *    startup nudge or default motion of any kind.
 *
 *  CHANGE LOG:
 *    RX_0.01 - Initial version. Non-blocking stepper driver tied
 *              to Board A's joystick movement state, plus local
 *              UP/DOWN button reporting back to Board A.
 *    RX_0.02 - Added throttled Serial printout of the incoming
 *              joystick xValue + classified movement state, and
 *              made the "idle until real data arrives" behavior
 *              explicit in comments (it was already the actual
 *              behavior in 0.01, just documented now).
 * ============================================================
 */

#include <esp_now.h>
#include <WiFi.h>

// ================= ESP-NOW CONFIG =================
// Board A's MAC: 70:4B:CA:69:53:10
uint8_t peerMac[] = {0x70, 0x4B, 0xCA, 0x69, 0x53, 0x10};

const unsigned long CONNECTION_TIMEOUT = 500; // ms

typedef struct struct_message {
  uint8_t senderId;
  int xValue;
  uint8_t buttonState;
} struct_message;

struct_message outgoing;
struct_message incoming;

esp_now_peer_info_t peerInfo;
volatile unsigned long lastReceiveTime = 0;
volatile int remoteXValue = 0; // latest raw xValue received from Board A

// ================= MOVEMENT / THRESHOLD CONFIG =================
// Kept identical to Board A's thresholds on purpose -- both
// boards must agree on where NEUTRAL / UP / DOWN begin and end.
const int JOY_UP_THRESHOLD = 3000;
const int JOY_DOWN_THRESHOLD = 2780;

enum MovementState { MOVE_NEUTRAL, MOVE_UP, MOVE_DOWN };
volatile MovementState currentMovement = MOVE_NEUTRAL;

// ================= STEPPER (A4988) CONFIG =================
const int STEP_PIN = 4;
const int DIR_PIN  = 5;
const int ENA_PIN  = 21; // active LOW = driver enabled

unsigned long stepPulseUs = 1000; // half-period in microseconds; lower = faster
unsigned long lastStepToggleTime = 0;
bool stepPinState = false;

bool lastDirIsUp = true;       // tracks which direction DIR_PIN is currently set to
bool dirInitialized = false;
unsigned long dirSettleUntil = 0; // brief pause after a direction change before stepping resumes
const unsigned long DIR_SETTLE_US = 20; // A4988 wants DIR stable a short time before STEP toggles

// ================= BUTTON CONFIG =================
const int BTN_UP_PIN = 32;
const int BTN_DOWN_PIN = 33;
const unsigned long DEBOUNCE_MS = 30;

int lastRawUp = HIGH;
int lastRawDown = HIGH;
unsigned long lastUpChangeTime = 0;
unsigned long lastDownChangeTime = 0;
bool debouncedUpPressed = false;
bool debouncedDownPressed = false;

uint8_t localButtonState = 0; // 0 = idle, 1 = UP pressed, 2 = DOWN pressed

// ================= STATUS LED =================
const int LED_PIN = 2;
unsigned long lastBlinkTime = 0;
bool blinkState = false;
bool wasConnected = false;

// ================= SEND TIMING =================
unsigned long lastSendTime = 0;
const unsigned long SEND_INTERVAL_CONNECTED = 20; // ms, matches Board A's send rate
const unsigned long SEND_INTERVAL_SEARCHING = 50; // ms, slower while searching

unsigned long lastSearchPrint = 0;

// ================= SERIAL DEBUG PRINT TIMING =================
unsigned long lastSerialPrint = 0;
const unsigned long SERIAL_PRINT_INTERVAL = 200; // ms, throttled so it stays readable

// ================= FUNCTION DECLARATIONS =================
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status);
void onDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len);
MovementState classifyMovement(int xValue);
void updateButtons();
void updateStepper(MovementState state, bool isConnected);

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);

  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENA_PIN, OUTPUT);
  digitalWrite(ENA_PIN, HIGH); // start disabled until we're actually connected
  digitalWrite(STEP_PIN, LOW);

  pinMode(BTN_UP_PIN, INPUT_PULLUP);
  pinMode(BTN_DOWN_PIN, INPUT_PULLUP);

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

// ============================================================
//  ESP-NOW CALLBACKS
// ============================================================
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {}

void onDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  memcpy(&incoming, incomingData, sizeof(incoming));
  lastReceiveTime = millis();

  if (incoming.senderId == 1) {
    remoteXValue = incoming.xValue;
    currentMovement = classifyMovement(remoteXValue);
  }
}

// ============================================================
//  MOVEMENT CLASSIFICATION (mirrors Board A's own logic)
// ============================================================
MovementState classifyMovement(int xValue) {
  if (xValue > JOY_UP_THRESHOLD) return MOVE_UP;
  if (xValue < JOY_DOWN_THRESHOLD) return MOVE_DOWN;
  return MOVE_NEUTRAL;
}

const char *movementToString(MovementState state) {
  switch (state) {
    case MOVE_UP: return "UP";
    case MOVE_DOWN: return "DOWN";
    default: return "NEUTRAL";
  }
}

// ============================================================
//  BUTTON DEBOUNCE
//  Simple time-based debounce per button. Buttons are wired
//  INPUT_PULLUP, so a pressed button reads LOW.
// ============================================================
void updateButtons() {
  int rawUp = digitalRead(BTN_UP_PIN);
  int rawDown = digitalRead(BTN_DOWN_PIN);
  unsigned long now = millis();

  if (rawUp != lastRawUp) {
    lastUpChangeTime = now;
    lastRawUp = rawUp;
  }
  if (now - lastUpChangeTime >= DEBOUNCE_MS) {
    debouncedUpPressed = (rawUp == LOW);
  }

  if (rawDown != lastRawDown) {
    lastDownChangeTime = now;
    lastRawDown = rawDown;
  }
  if (now - lastDownChangeTime >= DEBOUNCE_MS) {
    debouncedDownPressed = (rawDown == LOW);
  }

  // UP takes priority if somehow both are held at once.
  if (debouncedUpPressed) {
    localButtonState = 1;
  } else if (debouncedDownPressed) {
    localButtonState = 2;
  } else {
    localButtonState = 0;
  }
}

// ============================================================
//  NON-BLOCKING STEPPER DRIVER
//  Called every loop() pass. Generates STEP pulses using
//  micros() comparisons instead of delayMicroseconds(), so it
//  never blocks ESP-NOW receive processing or button reads.
// ============================================================
void updateStepper(MovementState state, bool isConnected) {
  // Safety: cut power to the driver whenever we're not
  // connected, regardless of any stale movement state.
  if (!isConnected) {
    digitalWrite(ENA_PIN, HIGH); // disable
    digitalWrite(STEP_PIN, LOW);
    stepPinState = false;
    dirInitialized = false; // force a clean direction re-sync once reconnected
    return;
  }

  digitalWrite(ENA_PIN, LOW); // enabled while connected (even at NEUTRAL, for holding torque)

  if (state == MOVE_NEUTRAL) {
    digitalWrite(STEP_PIN, LOW);
    stepPinState = false;
    return;
  }

  bool wantDirUp = (state == MOVE_UP); // UP -> CW (DIR HIGH), DOWN -> CCW (DIR LOW)

  if (!dirInitialized || wantDirUp != lastDirIsUp) {
    digitalWrite(DIR_PIN, wantDirUp ? HIGH : LOW);
    lastDirIsUp = wantDirUp;
    dirInitialized = true;
    digitalWrite(STEP_PIN, LOW);
    stepPinState = false;
    dirSettleUntil = micros() + DIR_SETTLE_US; // let DIR line settle before stepping
    lastStepToggleTime = micros();
    return;
  }

  unsigned long now = micros();
  if ((long)(now - dirSettleUntil) < 0) return; // still settling after a direction change

  if (now - lastStepToggleTime >= stepPulseUs) {
    stepPinState = !stepPinState;
    digitalWrite(STEP_PIN, stepPinState ? HIGH : LOW);
    lastStepToggleTime = now;
  }
}

// ============================================================
//  MAIN LOOP
// ============================================================
void loop() {
  bool isConnected = (millis() - lastReceiveTime < CONNECTION_TIMEOUT);

  // Connection state transition logging
  if (isConnected && !wasConnected) {
    Serial.println("Connected to Board A!");
  }
  if (!isConnected && wasConnected) {
    Serial.println("Connection lost. Searching...");
  }
  wasConnected = isConnected;

  // Status LED: solid while connected, blink while searching
  if (isConnected) {
    digitalWrite(LED_PIN, HIGH);
  } else if (millis() - lastBlinkTime >= 300) {
    blinkState = !blinkState;
    digitalWrite(LED_PIN, blinkState ? HIGH : LOW);
    lastBlinkTime = millis();
  }

  updateButtons();

  // Force NEUTRAL whenever disconnected, even if the last
  // packet from A said otherwise -- see MOTOR SAFETY note above.
  MovementState effectiveMovement = isConnected ? currentMovement : MOVE_NEUTRAL;
  updateStepper(effectiveMovement, isConnected);

  // Send button state (and heartbeat) back to Board A on a
  // non-blocking timer -- faster while connected, slower while
  // searching, same pattern Board A uses.
  unsigned long sendInterval = isConnected ? SEND_INTERVAL_CONNECTED : SEND_INTERVAL_SEARCHING;
  if (millis() - lastSendTime >= sendInterval) {
    outgoing.senderId = 2;
    outgoing.xValue = 0; // unused in this direction
    outgoing.buttonState = localButtonState;
    esp_now_send(peerMac, (uint8_t *)&outgoing, sizeof(outgoing));
    lastSendTime = millis();
  }

  if (!isConnected && millis() - lastSearchPrint >= 1000) {
    Serial.println("Waiting for connection... Searching...");
    lastSearchPrint = millis();
  }

  // Throttled joystick debug printout. Shows the last xValue
  // received from Board A and what it's currently being
  // classified as. If the link is down, xValue is stale/frozen
  // and the printout says so -- the motor itself is already
  // stopped in that case (see updateStepper()'s isConnected check).
  if (millis() - lastSerialPrint >= SERIAL_PRINT_INTERVAL) {
    Serial.print("Joystick xValue: ");
    Serial.print(remoteXValue);
    Serial.print("  Movement: ");
    Serial.print(movementToString(effectiveMovement));
    Serial.print("  Link: ");
    Serial.println(isConnected ? "connected" : "SEARCHING (stale value)");
    lastSerialPrint = millis();
  }
}
