/*
 * debug_bluetooth.ino — Debug & Calibration Tool (USB Serial Monitor)
 * Maze Solver Robot — Arduino Nano
 *
 * PURPOSE: Configure, test, and run the SLRB maze solver via Serial Monitor.
 *          All calibration values are saved to EEPROM and persist across reboots.
 *
 * AUTO-START SEQUENCE (no button needed):
 *   Power on → 5s delay → Record end-color from TCS3200
 *             → 5s delay → Start SLRB maze solving
 *   Send P via Serial Monitor to pause at any time.
 *
 * SERIAL MONITOR: Set baud rate to 115200
 *
 * ─────────────── COMMAND REFERENCE ───────────────
 *   G         → Start SLRB maze navigation
 *   P         → Pause / stop everything
 *   S         → Stream 3 ultrasonic sensor values (400ms)
 *   c         → Single color sensor read
 *
 *   b<val>    → Set BOTH motor speeds (0-255), test 1s  e.g. b150
 *   ml<val>   → Set Left  motor speed             e.g. ml150
 *   mr<val>   → Set Right motor speed             e.g. mr155
 *   tl<val>   → Set Left  turn time (ms)          e.g. tl400
 *   tr<val>   → Set Right turn time (ms)          e.g. tr400
 *   u<val>    → Set U-turn time (ms)              e.g. u800
 *   X<val>    → Set delay BEFORE turn (ms)        e.g. X80
 *   Y<val>    → Set delay AFTER  turn (ms)        e.g. Y80
 *   W<val>    → Set wall-stop distance (cm)       e.g. W5.0
 *
 *   M         → Run Motor Test Sequence
 *   R         → Read all current saved values
 *   E         → Erase EEPROM (reset to defaults)
 *   H         → Show this help
 * ──────────────────────────────────────────────────
 *
 * WIRING:
 *   L298N  → IN1=D5(PWM) IN2=D6(PWM) IN3=D9(PWM) IN4=D10(PWM)
 *   US L   → Trig=D11  Echo=D12
 *   US F   → Trig=D7   Echo=D8
 *   US R   → Trig=D2   Echo=D3
 *   TCS3200→ S0=A0 S1=A1 S2=A2 S3=A3 OUT=A4 OE=A5
 */

#include "config.h"
#include "motors.h"
#include "sensors.h"
#include "color_sensor.h"
#include <EEPROM.h>

// ============================================================
//  EEPROM addresses for SLRB-specific values
//  (config.h occupies 0-24; we use 25+ to avoid collision)
// ============================================================
#define SM_ADDR_TURN_L   25   // int   2B
#define SM_ADDR_TURN_R   27   // int   2B
#define SM_ADDR_WALL_ST  29   // float 4B
#define DEF_WALL_STOP    5.0f // cm — stop forward when front < this

// ============================================================
//  RUNTIME TUNABLE VARIABLES (loaded from EEPROM on boot)
// ============================================================
int   leftBaseSpeed;
int   rightBaseSpeed;
int   turnL_ms;       // left  90° turn duration
int   turnR_ms;       // right 90° turn duration
int   uTurnTime;
float wallStop;       // front sensor stop distance (cm)
int   delayBeforeTurn;
int   delayAfterTurn;

// End-point color
int   endR, endG, endB;
bool  endColorValid = false;
bool  celebrating   = false;

// Run state
bool  isRunningSLRB   = false;
bool  sensorStreaming  = false;
unsigned long lastStreamTime = 0;
const int STREAM_INTERVAL = 400;

// ============================================================
//  PROTOTYPES
// ============================================================
void processCommand(String cmd);
void navigate();
void cautionForward(int ms);
void doTurnLeft();
void doTurnRight();
void doUTurn();
bool endColorSeen();
void streamSensors();
void printColorReading();
void printAllValues();
void printHelp();
void runMotorTest();
void saveSlrbSettings();

// ============================================================
//  SETUP — Auto-start sequence
// ============================================================
void setup() {
  Serial.begin(115200);

  motorsInit();
  sensorsInit();
  colorInit();

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // Load settings from EEPROM
  uint8_t magic0;
  EEPROM.get(EEPROM_ADDR_MAGIC, magic0);
  int turn90Temp = DEFAULT_TURN_90_DELAY;
  if (magic0 == EEPROM_MAGIC_BYTE) {
    EEPROM.get(EEPROM_ADDR_BASE_SPEED_L, leftBaseSpeed);
    EEPROM.get(EEPROM_ADDR_BASE_SPEED_R, rightBaseSpeed);
    EEPROM.get(EEPROM_ADDR_TURN90,       turn90Temp);
    EEPROM.get(EEPROM_ADDR_UTURN,        uTurnTime);
    EEPROM.get(EEPROM_ADDR_DELAY_BEF,    delayBeforeTurn);
    EEPROM.get(EEPROM_ADDR_DELAY_AFT,    delayAfterTurn);
  } else {
    leftBaseSpeed   = DEFAULT_LEFT_BASE_SPEED;
    rightBaseSpeed  = DEFAULT_RIGHT_BASE_SPEED;
    uTurnTime       = DEFAULT_TURN_180_DELAY;
    delayBeforeTurn = DEFAULT_DELAY_BEFORE_TURN;
    delayAfterTurn  = DEFAULT_DELAY_AFTER_TURN;
  }

  // Load SLRB-specific settings
  uint8_t magic;
  EEPROM.get(EEPROM_ADDR_MAGIC, magic);
  if (magic == EEPROM_MAGIC_BYTE) {
    EEPROM.get(SM_ADDR_TURN_L,  turnL_ms);
    EEPROM.get(SM_ADDR_TURN_R,  turnR_ms);
    EEPROM.get(SM_ADDR_WALL_ST, wallStop);
    if (turnL_ms <= 0 || turnL_ms > 5000) turnL_ms = turn90Temp;
    if (turnR_ms <= 0 || turnR_ms > 5000) turnR_ms = turn90Temp;
    if (wallStop <= 0 || wallStop > 50)   wallStop  = DEF_WALL_STOP;
  } else {
    turnL_ms = turn90Temp;
    turnR_ms = turn90Temp;
    wallStop  = DEF_WALL_STOP;
  }

  Serial.println(F("================================"));
  Serial.println(F(" MAZE SOLVER DEBUG — SLRB Mode"));
  Serial.println(F(" 115200 baud | Send H for help"));
  Serial.println(F("================================"));
  printAllValues();

  // ── AUTO-START: 5s → Record Color → 5s → Go ───────────────
  Serial.println(F("\n[AUTO] Recording end-color in 5 seconds..."));
  Serial.println(F("       Place sensor over the end-point color!"));
  digitalWrite(LED_PIN, HIGH);
  delay(5000);

  // Record color
  endR = readRed();
  endG = readGreen();
  endB = readBlue();
  endColorValid = true;

  // Save to EEPROM
  EEPROM.put(EEPROM_ADDR_END_R,     endR);
  EEPROM.put(EEPROM_ADDR_END_G,     endG);
  EEPROM.put(EEPROM_ADDR_END_B,     endB);
  EEPROM.put(EEPROM_ADDR_END_VALID, (uint8_t)0x01);

  digitalWrite(LED_PIN, LOW);
  Serial.print(F("[REC] End color: R="));
  Serial.print(endR);
  Serial.print(F(" G=")); Serial.print(endG);
  Serial.print(F(" B=")); Serial.println(endB);

  Serial.println(F("\n[AUTO] Starting maze in 5 seconds..."));
  Serial.println(F("       Place bot at maze entrance!"));
  // Blink LED during countdown
  for (int i = 0; i < 25; i++) {
    digitalWrite(LED_PIN, (i % 2 == 0) ? HIGH : LOW);
    delay(200);  // 25 × 200ms = 5000ms
  }
  digitalWrite(LED_PIN, LOW);

  isRunningSLRB = true;
  Serial.println(F("[GO] Maze solving STARTED! Send P to pause."));
}

// ============================================================
//  MAIN LOOP
// ============================================================
void loop() {
  // Handle incoming commands (USB Serial Monitor)
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() > 0) processCommand(cmd);
  }

  // Celebration spin
  if (celebrating) {
    turnRight(300);
    return;
  }

  // SLRB navigation
  if (isRunningSLRB) {
    navigate();
    return;
  }

  // Sensor streaming at 400ms interval
  if (sensorStreaming && millis() - lastStreamTime > STREAM_INTERVAL) {
    lastStreamTime = millis();
    streamSensors();
  }
}

// ============================================================
//  SLRB NAVIGATION  (Straight → Left → Right → Back)
// ============================================================
void navigate() {
  // Check end color while running
  if (endColorValid && endColorSeen()) {
    stopMotors();
    isRunningSLRB = false;
    celebrating = true;
    Serial.println(F("[DONE] End color found! Celebrating!"));
    Serial.println(F("       Send P to stop."));
    return;
  }

  float frontDist = readFront();
  bool  wF = (frontDist < WALL_THRESHOLD);

  if (!wF) {
    // S — Front clear: drive forward (sensor-monitored)
    cautionForward(50);
  } else {
    // Front wall — check L, R, Back
    bool wL = wallLeft();
    bool wR = wallRight();

    if (!wL) {
      doTurnLeft();          // L — left is open
    } else if (!wR) {
      doTurnRight();         // R — right is open
    } else {
      doUTurn();             // B — dead end, turn back
    }
  }
}

// ============================================================
//  END COLOR DETECTION
// ============================================================
bool endColorSeen() {
  int r = readRed(), g = readGreen(), b = readBlue();
  return (abs(r - endR) < COLOR_TOL &&
          abs(g - endG) < COLOR_TOL &&
          abs(b - endB) < COLOR_TOL);
}

// ============================================================
//  CAUTION FORWARD
//  Moves forward for `ms` ms, stops early if front < wallStop
// ============================================================
void cautionForward(int ms) {
  moveForward(leftBaseSpeed, rightBaseSpeed);
  unsigned long start = millis();
  while (millis() - start < (unsigned long)ms) {
    float fd = readFront();
    if (fd < wallStop || fd > 200.0) break;
    delay(10);
  }
  stopMotors();
}

// ============================================================
//  TURN HELPERS
// ============================================================
void doTurnLeft() {
  cautionForward(delayBeforeTurn);
  delay(80);
  Serial.println(F("[NAV] Left"));
  turnLeft(turnL_ms);
  moveForward(leftBaseSpeed, rightBaseSpeed);
  delay(delayAfterTurn);
  stopMotors();
  delay(30);
}

void doTurnRight() {
  cautionForward(delayBeforeTurn);
  delay(80);
  Serial.println(F("[NAV] Right"));
  turnRight(turnR_ms);
  moveForward(leftBaseSpeed, rightBaseSpeed);
  delay(delayAfterTurn);
  stopMotors();
  delay(30);
}

void doUTurn() {
  stopMotors();
  delay(delayBeforeTurn);
  Serial.println(F("[NAV] U-turn"));
  uTurn(uTurnTime);
  moveForward(leftBaseSpeed, rightBaseSpeed);
  delay(delayAfterTurn);
  stopMotors();
  delay(30);
}

// ============================================================
//  COMMAND PROCESSING
// ============================================================
void processCommand(String cmd) {
  if (cmd.length() == 0) return;
  char first = cmd.charAt(0);

  // ── G: Start SLRB navigation ──
  if (cmd == "G" || cmd == "g") {
    isRunningSLRB   = true;
    celebrating     = false;
    sensorStreaming = false;
    Serial.println(F("[GO] SLRB navigation STARTED. Send P to stop."));
    return;
  }

  // ── S: Start sensor streaming ──
  if (cmd == "S" || cmd == "s") {
    sensorStreaming = true;
    Serial.println(F("[OK] Sensor streaming ON (400ms)"));
    Serial.println(F("Format: L:<cm> F:<cm> R:<cm> | WL:0/1 WF:0/1 WR:0/1"));
    return;
  }

  // ── P: Pause all ──
  if (cmd == "P" || cmd == "p") {
    sensorStreaming = false;
    if (isRunningSLRB || celebrating) {
      isRunningSLRB = false;
      celebrating   = false;
      stopMotors();
      Serial.println(F("[OK] STOPPED. Send G to restart."));
    } else {
      Serial.println(F("[OK] Streaming PAUSED."));
    }
    return;
  }

  // ── c: Color sensor read ──
  if (cmd == "c" || cmd == "C") { printColorReading(); return; }

  // ── M: Motor test ──
  if (cmd == "M" || cmd == "m") { runMotorTest(); return; }

  // ── R: Read all values ──
  if (cmd == "R") { printAllValues(); return; }

  // ── H: Help ──
  if (cmd == "H" || cmd == "h") { printHelp(); return; }

  // ── E: Erase EEPROM ──
  if (cmd == "E") {
    EEPROM.put(EEPROM_ADDR_MAGIC, (uint8_t)0xFF);
    EEPROM.put(EEPROM_ADDR_END_VALID, (uint8_t)0x00);
    leftBaseSpeed   = DEFAULT_LEFT_BASE_SPEED;
    rightBaseSpeed  = DEFAULT_RIGHT_BASE_SPEED;
    turnL_ms        = DEFAULT_TURN_90_DELAY;
    turnR_ms        = DEFAULT_TURN_90_DELAY;
    uTurnTime       = DEFAULT_TURN_180_DELAY;
    delayBeforeTurn = DEFAULT_DELAY_BEFORE_TURN;
    delayAfterTurn  = DEFAULT_DELAY_AFTER_TURN;
    wallStop        = DEF_WALL_STOP;
    endColorValid   = false;
    Serial.println(F("[OK] EEPROM erased! Defaults restored."));
    printAllValues();
    return;
  }

  // ── ml<val>: Left speed ──
  if (cmd.startsWith("ml") || cmd.startsWith("ML")) {
    leftBaseSpeed = constrain(cmd.substring(2).toInt(), 0, 255);
    EEPROM.put(EEPROM_ADDR_MAGIC,        (uint8_t)EEPROM_MAGIC_BYTE);
    EEPROM.put(EEPROM_ADDR_BASE_SPEED_L, leftBaseSpeed);
    Serial.print(F("[SET] leftBaseSpeed = ")); Serial.println(leftBaseSpeed);
    return;
  }

  // ── mr<val>: Right speed ──
  if (cmd.startsWith("mr") || cmd.startsWith("MR")) {
    rightBaseSpeed = constrain(cmd.substring(2).toInt(), 0, 255);
    EEPROM.put(EEPROM_ADDR_MAGIC,        (uint8_t)EEPROM_MAGIC_BYTE);
    EEPROM.put(EEPROM_ADDR_BASE_SPEED_R, rightBaseSpeed);
    Serial.print(F("[SET] rightBaseSpeed = ")); Serial.println(rightBaseSpeed);
    return;
  }

  // ── b<val>: Both speeds + 1s test ──
  if (first == 'b' || first == 'B') {
    int v = constrain(cmd.substring(1).toInt(), 0, 255);
    leftBaseSpeed = rightBaseSpeed = v;
    EEPROM.put(EEPROM_ADDR_MAGIC,        (uint8_t)EEPROM_MAGIC_BYTE);
    EEPROM.put(EEPROM_ADDR_BASE_SPEED_L, leftBaseSpeed);
    EEPROM.put(EEPROM_ADDR_BASE_SPEED_R, rightBaseSpeed);
    Serial.print(F("[SET] Both speeds = ")); Serial.println(v);
    Serial.println(F("[TEST] Running 1s..."));
    moveForward(leftBaseSpeed, rightBaseSpeed); delay(1000); stopMotors();
    Serial.println(F("[TEST] Done."));
    return;
  }

  // ── tl<val>: Left turn time ──
  if (cmd.startsWith("tl") || cmd.startsWith("TL")) {
    int v = cmd.substring(2).toInt();
    if (v <= 0) { Serial.println(F("[ERR] Must be > 0")); return; }
    turnL_ms = v; saveSlrbSettings();
    Serial.print(F("[SET] turnL = ")); Serial.print(v); Serial.println(F("ms"));
    Serial.println(F("[TEST] Left turn..."));
    turnLeft(turnL_ms);
    return;
  }

  // ── tr<val>: Right turn time ──
  if (cmd.startsWith("tr") || cmd.startsWith("TR")) {
    int v = cmd.substring(2).toInt();
    if (v <= 0) { Serial.println(F("[ERR] Must be > 0")); return; }
    turnR_ms = v; saveSlrbSettings();
    Serial.print(F("[SET] turnR = ")); Serial.print(v); Serial.println(F("ms"));
    Serial.println(F("[TEST] Right turn..."));
    turnRight(turnR_ms);
    return;
  }

  // ── t<val>: Set BOTH turn times ──
  if (first == 't' || first == 'T') {
    int v = cmd.substring(1).toInt();
    if (v <= 0) { Serial.println(F("[ERR] Must be > 0")); return; }
    turnL_ms = turnR_ms = v; saveSlrbSettings();
    EEPROM.put(EEPROM_ADDR_TURN90, v);
    Serial.print(F("[SET] Both turns = ")); Serial.print(v); Serial.println(F("ms"));
    Serial.println(F("[TEST] Right turn..."));
    turnRight(turnR_ms);
    return;
  }

  // ── u<val>: U-turn time ──
  if (first == 'u' || first == 'U') {
    int v = cmd.substring(1).toInt();
    if (v <= 0) { Serial.println(F("[ERR] Must be > 0")); return; }
    uTurnTime = v;
    EEPROM.put(EEPROM_ADDR_MAGIC, (uint8_t)EEPROM_MAGIC_BYTE);
    EEPROM.put(EEPROM_ADDR_UTURN, uTurnTime);
    Serial.print(F("[SET] uTurnTime = ")); Serial.print(v); Serial.println(F("ms"));
    Serial.println(F("[TEST] U-turn..."));
    uTurn(uTurnTime);
    return;
  }

  // ── X<val>: Delay before turn ──
  if (first == 'X') {
    delayBeforeTurn = cmd.substring(1).toInt();
    EEPROM.put(EEPROM_ADDR_MAGIC,     (uint8_t)EEPROM_MAGIC_BYTE);
    EEPROM.put(EEPROM_ADDR_DELAY_BEF, delayBeforeTurn);
    Serial.print(F("[SET] delayBefore = ")); Serial.print(delayBeforeTurn); Serial.println(F("ms"));
    return;
  }

  // ── Y<val>: Delay after turn ──
  if (first == 'Y') {
    delayAfterTurn = cmd.substring(1).toInt();
    EEPROM.put(EEPROM_ADDR_MAGIC,     (uint8_t)EEPROM_MAGIC_BYTE);
    EEPROM.put(EEPROM_ADDR_DELAY_AFT, delayAfterTurn);
    Serial.print(F("[SET] delayAfter = ")); Serial.print(delayAfterTurn); Serial.println(F("ms"));
    return;
  }

  // ── W<val>: Wall-stop distance ──
  if (first == 'W' || first == 'w') {
    float v = cmd.substring(1).toFloat();
    if (v <= 0) { Serial.println(F("[ERR] Must be > 0")); return; }
    wallStop = v; saveSlrbSettings();
    Serial.print(F("[SET] wallStop = ")); Serial.print(wallStop, 1); Serial.println(F("cm"));
    return;
  }

  // ── Unknown ──
  Serial.print(F("[ERR] Unknown: ")); Serial.println(cmd);
  Serial.println(F("Send H for help"));
}

// ============================================================
//  SAVE SLRB-SPECIFIC EEPROM VALUES
// ============================================================
void saveSlrbSettings() {
  EEPROM.put(EEPROM_ADDR_MAGIC, (uint8_t)EEPROM_MAGIC_BYTE);
  EEPROM.put(SM_ADDR_TURN_L,   turnL_ms);
  EEPROM.put(SM_ADDR_TURN_R,   turnR_ms);
  EEPROM.put(SM_ADDR_WALL_ST,  wallStop);
}

// ============================================================
//  MOTOR TEST
// ============================================================
void runMotorTest() {
  Serial.println(F("\n--- Motor Test ---"));
  Serial.println(F("1. L Fwd"));  moveForward(leftBaseSpeed,  0);               delay(800); stopMotors(); delay(400);
  Serial.println(F("2. L Bwd"));  moveBackward(leftBaseSpeed, 0);               delay(800); stopMotors(); delay(400);
  Serial.println(F("3. R Fwd"));  moveForward(0,  rightBaseSpeed);              delay(800); stopMotors(); delay(400);
  Serial.println(F("4. R Bwd"));  moveBackward(0, rightBaseSpeed);              delay(800); stopMotors(); delay(400);
  Serial.println(F("5. Both Fwd")); moveForward(leftBaseSpeed,  rightBaseSpeed); delay(800); stopMotors(); delay(400);
  Serial.println(F("6. Both Bwd")); moveBackward(leftBaseSpeed, rightBaseSpeed); delay(800); stopMotors();
  Serial.println(F("--- Done ---\n"));
}

// ============================================================
//  SENSOR STREAMING
// ============================================================
void streamSensors() {
  float l = readLeft(), f = readFront(), r = readRight();
  Serial.print(F("L:")); Serial.print(l, 1);
  Serial.print(F(" F:")); Serial.print(f, 1);
  Serial.print(F(" R:")); Serial.print(r, 1);
  Serial.print(F(" | WL:")); Serial.print(wallLeft()  ? 1 : 0);
  Serial.print(F(" WF:"));   Serial.print(wallFront() ? 1 : 0);
  Serial.print(F(" WR:"));   Serial.println(wallRight() ? 1 : 0);
}

// ============================================================
//  COLOR READ
// ============================================================
void printColorReading() {
  int r = readRed(), g = readGreen(), b = readBlue();
  DetectedColor c = detectColor();
  Serial.println(F("--- Color ---"));
  Serial.print(F("  R:")); Serial.print(r);
  Serial.print(F("  G:")); Serial.print(g);
  Serial.print(F("  B:")); Serial.print(b);
  Serial.print(F("  => ")); Serial.println(colorName(c));
}

// ============================================================
//  PRINT ALL VALUES
// ============================================================
void printAllValues() {
  Serial.println(F("\n===== CURRENT VALUES ====="));
  Serial.print(F("  leftSpeed    = ")); Serial.println(leftBaseSpeed);
  Serial.print(F("  rightSpeed   = ")); Serial.println(rightBaseSpeed);
  Serial.print(F("  turnL        = ")); Serial.print(turnL_ms);  Serial.println(F("ms"));
  Serial.print(F("  turnR        = ")); Serial.print(turnR_ms);  Serial.println(F("ms"));
  Serial.print(F("  uTurn        = ")); Serial.print(uTurnTime); Serial.println(F("ms"));
  Serial.print(F("  delayBefore  = ")); Serial.print(delayBeforeTurn); Serial.println(F("ms"));
  Serial.print(F("  delayAfter   = ")); Serial.print(delayAfterTurn);  Serial.println(F("ms"));
  Serial.print(F("  wallStop     = ")); Serial.print(wallStop, 1); Serial.println(F("cm"));
  if (endColorValid) {
    Serial.print(F("  endColor     = R:")); Serial.print(endR);
    Serial.print(F(" G:")); Serial.print(endG);
    Serial.print(F(" B:")); Serial.println(endB);
  } else {
    Serial.println(F("  endColor     = [NOT SET]"));
  }
  uint8_t magic; EEPROM.get(EEPROM_ADDR_MAGIC, magic);
  Serial.println(magic == EEPROM_MAGIC_BYTE ? F("  [EEPROM: SAVED]") : F("  [EEPROM: DEFAULTS]"));
  Serial.println(F("=========================="));
}

// ============================================================
//  HELP
// ============================================================
void printHelp() {
  Serial.println(F("\n====== COMMANDS ======"));
  Serial.println(F(" AUTO: Power on → 5s → Record color → 5s → Go"));
  Serial.println(F(" RUN:"));
  Serial.println(F("  G       Start SLRB navigation"));
  Serial.println(F("  P       Stop / pause all"));
  Serial.println(F(" SENSORS:"));
  Serial.println(F("  S       Stream sensors (400ms)"));
  Serial.println(F("  c       Color sensor read"));
  Serial.println(F(" CALIBRATION (saved to EEPROM):"));
  Serial.println(F("  b<v>    Both speeds   e.g. b150"));
  Serial.println(F("  ml<v>   Left  speed   e.g. ml150"));
  Serial.println(F("  mr<v>   Right speed   e.g. mr155"));
  Serial.println(F("  tl<v>   Left  turn ms e.g. tl400"));
  Serial.println(F("  tr<v>   Right turn ms e.g. tr400"));
  Serial.println(F("  t<v>    Both  turns   e.g. t400"));
  Serial.println(F("  u<v>    U-turn ms     e.g. u800"));
  Serial.println(F("  X<v>    Delay before  e.g. X80"));
  Serial.println(F("  Y<v>    Delay after   e.g. Y80"));
  Serial.println(F("  W<v>    Wall stop cm  e.g. W5.0"));
  Serial.println(F(" SYSTEM:"));
  Serial.println(F("  M       Motor test"));
  Serial.println(F("  R       Read all values"));
  Serial.println(F("  E       Erase EEPROM (reset)"));
  Serial.println(F("  H       This help"));
  Serial.println(F("======================\n"));
}
