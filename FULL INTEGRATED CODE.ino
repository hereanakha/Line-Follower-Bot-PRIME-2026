// ============================================
// LINE FOLLOWER 2.0 - FULL INTEGRATED CODE
// ============================================

#include <SPI.h>
#include <MFRC522.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ============================================
// SENSOR DATA STRUCT - moved to top of file
// (Arduino auto-generates function prototypes right after the
// includes, so any custom struct used as a return type or parameter
// MUST be defined before that point, or compilation fails.)
// ============================================
struct SensorData {
  int   activeCount;
  bool  leftSeen;
  bool  rightSeen;
  bool  centerSeen;
  bool  allWhite;
  bool  allBlack;
  float error;
};

// ---- IR sensor pins ----
const int irPins[8] = {29, 28, 27, 26, 33, 32, 31, 30};

// ---- Motor driver pins ----
const int IN1 = 22, IN2 = 23, IN3 = 24, IN4 = 25;
const int ENA = 2, ENB = 3;

// ---- Buzzer ----
const int BUZZER = 8;

// ---- RGB ----
#define LED_R 9
#define LED_G 10
#define LED_B 11

// ---- RFID ----
#define SS_PIN 53
#define RST_PIN 5
MFRC522 rfid(SS_PIN, RST_PIN);
MFRC522::MIFARE_Key key;

// ---- UID -> TASK MAPPING (real UIDs from coordinator's PDF) ----
struct TagMap { const char* uid; const char* command; };
TagMap tagTable[] = {
  {"b9314907", "STOP"},
  {"29badfb7", "DIR:RIGHT"},
  {"296cecb7", "DIR:LEFT"},
  {"39490fb7", "DIS:HOPE"},
  {"396e46b7", "REVEND"},
  {"39381fb7", "REVSTART"},
  {"39b59bb7", "ROT:3"},
  {"39c620b7", "TONE:TIME:12"},
  {"49f183b7", "BOMBEND"},
  {"19d731b7", "BOMB"},
  {"39024ab7", "FOLLOW"},
  {"39df28b7", "TIME:08"},
  {"499d75b7", "SEQ:RGBOBGRO"}
};
const int tagTableSize = 13;

// Reads the UID of whatever card is currently present and returns it
// as a lowercase hex string, matching the format used in tagTable[].
String getUIDString() {
  String uidStr = "";
  for (byte i = 0; i < rfid.uid.size; i++) {
    if (rfid.uid.uidByte[i] < 0x10) uidStr += "0";
    uidStr += String(rfid.uid.uidByte[i], HEX);
  }
  uidStr.toLowerCase();
  return uidStr;
}

// Looks up a scanned UID in tagTable[] and returns its command,
// or "" if the UID isn't recognized.
String lookupTagByUID(String uidStr) {
  for (int i = 0; i < tagTableSize; i++) {
    if (uidStr.equals(tagTable[i].uid)) {
      return String(tagTable[i].command);
    }
  }
  Serial.print("Unknown UID scanned: ");
  Serial.println(uidStr);
  return "";
}

// Single-shot, non-blocking RFID check: reads a card if one is present
// this instant and returns its mapped command, or "" if nothing is there.
// Safe to call every iteration of any busy-wait loop so a tag is never
// missed while the robot is turning, recovering, or bridging a gap.
String pollRFID() {
  if (rfid.PICC_IsNewCardPresent() && rfid.PICC_ReadCardSerial()) {
    String uidStr = getUIDString();
    String tag = lookupTagByUID(uidStr);
    rfid.PICC_HaltA(); rfid.PCD_StopCrypto1();
    return tag;
  }
  return "";
}

// ---- OLED ----
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ---- PID ----
float Kp = 25.0;
float Ki = 0.0;
float Kd = 10.0;
float lastError = 0;
float integral  = 0;

// ---- Speed ----
int baseSpeed = 60;
int maxTurn = 50;
int weights[8] = {-4, -3, -2, -1, 1, 2, 3, 4};

// ---- Direction memory (change 7) ----
enum LastDirection { DIR_LEFT, DIR_CENTER, DIR_RIGHT };
LastDirection lastSeen = DIR_CENTER;

// ---- State flags ----
int  pendingDirection = 0;   // 0=none 1=left 2=right
bool isReversing      = false;
bool followMode       = false;
bool bombActive       = false;
bool finished         = false;

// ---- Non-blocking tone ----
bool          toneTaskActive = false;
unsigned long toneTaskEnd    = 0;
int           toneNoteIndex  = 0;
unsigned long toneNextNote   = 0;

// ---- Pirates melody ----
int potcNotes[]     = {392,440,392,349,392,440,392,523,392,440,392};
int potcDurations[] = {200,200,200,200,200,200,200,400,200,200,400};
int potcLen = 11;

// ============================================
// SENSOR READING
// ============================================

SensorData readSensors() {
  SensorData s;
  int weightedSum = 0;
  s.activeCount = 0;
  s.leftSeen    = false;
  s.rightSeen   = false;
  s.centerSeen  = false;

  for (int i = 0; i < 8; i++) {
    int val = digitalRead(irPins[i]);
    if (val == HIGH) {
      s.activeCount++;
      weightedSum += weights[i];
      if (i <= 2)           s.leftSeen   = true;
      if (i >= 3 && i <= 4) s.centerSeen = true;
      if (i >= 5)           s.rightSeen  = true;
    }
  }

  s.allBlack = (s.activeCount == 0);
  s.allWhite = (s.activeCount == 8);
  s.error    = (s.activeCount > 0) ? (float)weightedSum / s.activeCount : 0.0;
  return s;
}

// ============================================
// MOTOR FUNCTIONS
// ============================================
void moveMotors(int leftSpeed, int rightSpeed) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, leftSpeed);
  analogWrite(ENB, rightSpeed);
}

void moveReverse(int leftSpeed, int rightSpeed) {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  analogWrite(ENA, leftSpeed);
  analogWrite(ENB, rightSpeed);
}

void rotateLeft(int spd) {
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, spd); analogWrite(ENB, spd);
}

void rotateRight(int spd) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  analogWrite(ENA, spd); analogWrite(ENB, spd);
}

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0); analogWrite(ENB, 0);
}

// ============================================
// OLED
// ============================================
void showDisplay(String line1, String line2 = "") {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setCursor(0, 10); display.println(line1);
  display.setCursor(0, 30); display.println(line2);
  display.display();
}

// ============================================
// RGB
// ============================================
void setRGB(int r, int g, int b) {
  analogWrite(LED_R, r);
  analogWrite(LED_G, g);
  analogWrite(LED_B, b);
}

void applyColor(char c) {
  if      (c == 'R') setRGB(255, 0,   0);
  else if (c == 'G') setRGB(0,   255, 0);
  else if (c == 'B') setRGB(0,   0, 255);
  else               setRGB(0,   0,   0);
}

// ============================================
// NON-BLOCKING TONE
// ============================================
void updateToneTask() {
  if (!toneTaskActive) return;
  if (millis() >= toneTaskEnd) {
    toneTaskActive = false;
    noTone(BUZZER);
    return;
  }
  if (millis() >= toneNextNote) {
    tone(BUZZER, potcNotes[toneNoteIndex], potcDurations[toneNoteIndex]);
    toneNextNote = millis() + potcDurations[toneNoteIndex] + 30;
    toneNoteIndex = (toneNoteIndex + 1) % potcLen;
  }
}

// ============================================
// RECOVERY FUNCTIONS (change 6)
// ============================================

// Singular responsibility: crawl forward to bridge a gap
// Returns true if line found
bool gapFill() {
  unsigned long start = millis();
  while (millis() - start < 300) {
    isReversing ? moveReverse(80, 80) : moveMotors(80, 80);
    String tag = pollRFID();
    if (tag.length() > 0) { stopMotors(); executeTag(tag); return true; }
    SensorData s = readSensors();
    if (!s.allBlack) { stopMotors(); return true; }
    unsigned long w = millis(); while (millis() - w < 10); // FIXED
  }
  return false;
}

// Singular responsibility: rotate toward last seen direction to find line
// Returns true if line found
bool recoverRotate() {
  bool goRight = (lastSeen == DIR_RIGHT);
  unsigned long start = millis();
  unsigned long maxTime = 800;

  while (millis() - start < maxTime) {
    goRight ? rotateRight(180) : rotateLeft(180);
    unsigned long w = millis(); while (millis() - w < 50); // FIXED

    String tag = pollRFID();
    if (tag.length() > 0) { stopMotors(); executeTag(tag); return true; }

    SensorData s = readSensors();
    if (!s.allBlack) { stopMotors(); return true; }
  }
  stopMotors();
  return false;
}

// Singular responsibility: crawl forward as last resort after rotation
// Returns true if line found
bool recoverForward() {
  unsigned long start = millis();
  while (millis() - start < 400) {
    moveMotors(60, 60);
    unsigned long w = millis(); while (millis() - w < 20); // FIXED

    String tag = pollRFID();
    if (tag.length() > 0) { stopMotors(); executeTag(tag); return true; }

    SensorData s = readSensors();
    if (!s.allBlack) { stopMotors(); return true; }
  }
  stopMotors();
  return false;
}

void handleDeadEnd() {
  stopMotors();
  showDisplay("DEAD END", "U-Turn");
  unsigned long start = millis();
  while (millis() - start < 1500) {
    rotateRight(180);
    String tag = pollRFID();
    if (tag.length() > 0) { stopMotors(); executeTag(tag); return; }
    SensorData s = readSensors();
    if (!s.allBlack) { stopMotors(); return; }
  }
  stopMotors();
}

// ============================================
// JUNCTION HANDLER
// ============================================
void handleJunction() {
  // Creep forward to center bot over junction
  unsigned long creepStart = millis();
  while (millis() - creepStart < 150) {
    moveMotors(80, 80);
    String tag = pollRFID();
    if (tag.length() > 0) { stopMotors(); executeTag(tag); return; }
  }
  stopMotors();

  unsigned long pauseStart = millis();
  while (millis() - pauseStart < 100);

  if (followMode) {
    unsigned long fwdStart = millis();
    while (millis() - fwdStart < 200) {
      moveMotors(80, 80);
      String tag = pollRFID();
      if (tag.length() > 0) { stopMotors(); executeTag(tag); return; }
    }
  } else if (pendingDirection == 1) {
    unsigned long turnStart = millis();
    while (millis() - turnStart < 900) {
      rotateLeft(220);
      String tag = pollRFID();
      if (tag.length() > 0) { stopMotors(); executeTag(tag); pendingDirection = 0; return; }
      SensorData check = readSensors();
      if (check.centerSeen) break;
    }
    stopMotors();
    unsigned long p = millis(); while (millis() - p < 100);
    pendingDirection = 0;
  } else if (pendingDirection == 2) {
    unsigned long turnStart = millis();
    while (millis() - turnStart < 900) {
      rotateRight(220);
      String tag = pollRFID();
      if (tag.length() > 0) { stopMotors(); executeTag(tag); pendingDirection = 0; return; }
      SensorData check = readSensors();
      if (check.centerSeen) break;
    }
    stopMotors();
    unsigned long p = millis(); while (millis() - p < 100);
    pendingDirection = 0;
  } else {
    // No direction — go straight
    unsigned long fwdStart = millis();
    while (millis() - fwdStart < 200) {
      moveMotors(80, 80);
      String tag = pollRFID();
      if (tag.length() > 0) { stopMotors(); executeTag(tag); return; }
    }
  }

  // Search for line after turn
  unsigned long searchStart = millis();
  while (millis() - searchStart < 600) {
    SensorData s = readSensors();
    if (!s.allBlack) break;
    String tag = pollRFID();
    if (tag.length() > 0) { stopMotors(); executeTag(tag); return; }
    moveMotors(60, 60);
    unsigned long w = millis(); while (millis() - w < 20);
  }
  stopMotors();
}

// ============================================
// PID LINE FOLLOW
// ============================================
void pidFollow(SensorData s) {
  float error      = s.error;
  integral        += error;
  float derivative = error - lastError;
  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
  lastError        = error;
  correction       = constrain(correction, -maxTurn, maxTurn);

  int leftSpeed  = constrain(baseSpeed + correction, 0, 255);
  int rightSpeed = constrain(baseSpeed - correction, 0, 255);

  // ---- DIAGNOSTIC PRINT (remove once 45-degree issue is solved) ----
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 100) {
    lastPrint = millis();
    Serial.print("err="); Serial.print(error);
    Serial.print(" deriv="); Serial.print(derivative);
    Serial.print(" corr="); Serial.print(correction);
    Serial.print(" L="); Serial.print(leftSpeed);
    Serial.print(" R="); Serial.println(rightSpeed);
  }

  if (isReversing) {
    // Flip correction for reverse
    moveReverse(
      constrain(baseSpeed - correction, 0, 255),
      constrain(baseSpeed + correction, 0, 255)
    );
  } else {
    moveMotors(leftSpeed, rightSpeed);
  }
}

// ============================================
// TASKS
// ============================================
void taskSEQ(String seq) {
  showDisplay("SEQ TASK", seq);
  unsigned long showEnd = millis() + 1000;
  while (millis() < showEnd);

  unsigned long start = millis();
  int duration = 400;
  while (millis() - start < 8000) {
    for (int i = 0; i < 8; i++) {
      applyColor(seq[i]);
      showDisplay("SEQ", String((millis() - start) / 1000) + "s");
      unsigned long colStart = millis();
      while (millis() - colStart < (unsigned long)duration);
      if (millis() - start >= 8000) break;
    }
    if (duration > 100) duration -= 100;
  }
  setRGB(0, 0, 0);
}

String readCardText();

void taskBOMB() {
  bombActive = true;
  stopMotors();
  showDisplay("BOMB", "ACTIVE");
  unsigned long d = millis();
  while (millis() - d < 1000) {
    if (pollRFID() == "BOMBEND") { bombActive = false; break; }
  }

  while (bombActive) {
    for (int i = 3; i >= 1 && bombActive; i--) {
      showDisplay("BOMB", "T-" + String(i));
      setRGB(255, 0, 0);
      unsigned long f1 = millis();
      while (millis() - f1 < 100) {
        if (pollRFID() == "BOMBEND") { bombActive = false; break; }
      }
      setRGB(0, 0, 0);
      unsigned long f2 = millis();
      while (bombActive && millis() - f2 < 100) {
        if (pollRFID() == "BOMBEND") { bombActive = false; break; }
      }
      if (!bombActive) break;
      tone(BUZZER, 500 * (4 - i), 200);
      unsigned long f3 = millis();
      while (millis() - f3 < 700) {
        if (pollRFID() == "BOMBEND") { bombActive = false; break; }
      }
    }
  }
  setRGB(0, 0, 0); noTone(BUZZER);
  showDisplay("BOMB END", "");
  unsigned long bd = millis(); while (millis() - bd < 500);
}

void taskTIME(int seconds) {
  stopMotors();
  showDisplay("TIMED HALT", "");
  unsigned long d = millis(); while (millis() - d < 1000);
  unsigned long start = millis();
  while (millis() - start < (unsigned long)seconds * 1000) {
    showDisplay("HALTED", String((millis() - start) / 1000) + " / " + String(seconds) + "s");
    unsigned long w = millis(); while (millis() - w < 200);
  }
  display.clearDisplay(); display.display();
}

void taskTONE(int seconds) {
  showDisplay("TONE", String(seconds) + "s");
  unsigned long d = millis(); while (millis() - d < 1000);
  toneTaskActive = true;
  toneTaskEnd    = millis() + (unsigned long)seconds * 1000;
  toneNoteIndex  = 0;
  toneNextNote   = millis();
  display.clearDisplay(); display.display();
}

void taskROT(int times) {
  stopMotors();
  showDisplay("ROTATE", String(times) + "x");
  unsigned long d = millis();
  while (millis() - d < 1000) {
    String tag = pollRFID();
    if (tag.length() > 0) { executeTag(tag); return; }
  }
  for (int i = 0; i < times; i++) {
    unsigned long rotStart = millis();
    while (millis() - rotStart < 750) {
      rotateRight(200);
      String tag = pollRFID();
      if (tag.length() > 0) { stopMotors(); executeTag(tag); return; }
    }
    stopMotors();
    unsigned long p = millis();
    while (millis() - p < 200) {
      String tag = pollRFID();
      if (tag.length() > 0) { executeTag(tag); return; }
    }
  }
}

void taskDIS(String text) {
  showDisplay("MSG:", text);
  unsigned long d = millis(); while (millis() - d < 1000);
  showDisplay(text, "");
  unsigned long s = millis(); while (millis() - s < 5000);
  display.clearDisplay(); display.display();
}

void taskSTOP() {
  stopMotors();
  showDisplay("FINISH", "STOPPED");
  finished = true;
}

// ============================================
// RFID
// ============================================
String readCardText() {
  byte buffer[18]; byte size = sizeof(buffer); byte block = 1;
  MFRC522::StatusCode status = rfid.PCD_Authenticate(
    MFRC522::PICC_CMD_MF_AUTH_KEY_A, block, &key, &(rfid.uid));
  if (status != MFRC522::STATUS_OK) return "";
  status = rfid.MIFARE_Read(block, buffer, &size);
  if (status != MFRC522::STATUS_OK) return "";
  String result = "";
  for (byte i = 0; i < 16; i++) {
    if (buffer[i] == 0) break;
    result += (char)buffer[i];
  }
  result.trim();
  return result;
}

void executeTag(String tag) {
  showDisplay("TAG:", tag);
  if      (tag.startsWith("SEQ:"))        taskSEQ(tag.substring(4));
  else if (tag == "FOLLOW")               { followMode = true; }
  else if (tag == "BOMB")                 taskBOMB();
  else if (tag.startsWith("TIME:"))       taskTIME(tag.substring(5).toInt());
  else if (tag.startsWith("TONE:TIME:"))  taskTONE(tag.substring(10).toInt());
  else if (tag.startsWith("ROT:"))        taskROT(tag.substring(4).toInt());
  else if (tag == "REVSTART")             { isReversing = true; }
  else if (tag == "REVEND")               { isReversing = false; }
  else if (tag.startsWith("DIS:"))        taskDIS(tag.substring(4));
  else if (tag == "DIR:LEFT")             { pendingDirection = 1; followMode = false; }
  else if (tag == "DIR:RIGHT")            { pendingDirection = 2; followMode = false; }
  else if (tag == "STOP")                 taskSTOP();
}

// ============================================
// HARDWARE TEST
// ============================================
void runHardwareTest() {
  showDisplay("OLED", "WORKS!");
  unsigned long d = millis(); while (millis() - d < 2000);

  setRGB(255,0,0); d = millis(); while (millis()-d < 500);
  setRGB(0,255,0); d = millis(); while (millis()-d < 500);
  setRGB(0,0,255); d = millis(); while (millis()-d < 500);
  setRGB(0,0,0);

  for (int i = 0; i < potcLen; i++) {
    tone(BUZZER, potcNotes[i], potcDurations[i]);
    unsigned long nd = millis();
    while (millis() - nd < (unsigned long)(potcDurations[i] + 30));
  }
  noTone(BUZZER);

  taskSEQ("RROGBORR");

  showDisplay("BOMB TEST", "");
  d = millis(); while (millis()-d < 500);
  for (int i = 3; i >= 1; i--) {
    showDisplay("BOMB", "T-" + String(i));
    setRGB(255,0,0); d=millis(); while(millis()-d<100);
    setRGB(0,0,0);   d=millis(); while(millis()-d<100);
    tone(BUZZER, 500*(4-i), 200);
    d=millis(); while(millis()-d<700);
  }
  setRGB(0,0,0); noTone(BUZZER);

  taskDIS("PRIME");
  taskTIME(3);

  showDisplay("TEST DONE", "STARTING...");
  d = millis(); while (millis()-d < 2000);
  display.clearDisplay(); display.display();
}

// ============================================
// SETUP
// ============================================
void setup() {
  Serial.begin(9600);

  for (int i = 0; i < 8; i++) pinMode(irPins[i], INPUT);
  pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT);
  pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
  pinMode(ENA,OUTPUT); pinMode(ENB,OUTPUT);
  pinMode(BUZZER,OUTPUT);
  pinMode(LED_R,OUTPUT); pinMode(LED_G,OUTPUT); pinMode(LED_B,OUTPUT);

  SPI.begin();
  rfid.PCD_Init();
  for (byte i = 0; i < 6; i++) key.keyByte[i] = 0xFF;

  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay(); display.display();

  // runHardwareTest(); // uncomment to test hardware

  showDisplay("LINE FOLLOWER", "READY");
  unsigned long d = millis(); while (millis()-d < 1000);
}

// ============================================
// LOOP (changes 1, 2, 3, 4)
// ============================================
void loop() {
  // Always update non-blocking tone
  updateToneTask();

  // ── FINISH ─────────────────────────────────
  // Highest priority — if finished, do nothing
  if (finished) { stopMotors(); return; }

  // ── RFID CHECK (UID-based) ──────────────────
  String scannedTag = pollRFID();
  if (scannedTag.length() > 0) executeTag(scannedTag);

  // ── READ SENSORS ───────────────────────────
  SensorData s = readSensors();

  // ── UPDATE DIRECTION MEMORY (change 7) ─────
  if (!s.allBlack) {
    if      (s.error < -0.5) lastSeen = DIR_LEFT;
    else if (s.error >  0.5) lastSeen = DIR_RIGHT;
    else                     lastSeen = DIR_CENTER;
  }

  // ── CHOOSE ONE STATE ───────────────────────
  // Priority order (low → high):
  // Normal → Intersection → Gap → Dead End → Finish

  // INTERSECTION
  if (s.activeCount >= 6) {
    handleJunction();
    return;
  }

  // GAP — brief line loss, bridge it
  if (s.allBlack) {
    bool found = gapFill();
    if (found) return;

    // Still nothing after gap fill — dead end, do U-turn
    found = recoverRotate();
    if (!found) found = recoverForward(); // last resort
    if (!found) handleDeadEnd();
    return;
  }

  // NORMAL LINE FOLLOWING (includes reverse)
  pidFollow(s);
}