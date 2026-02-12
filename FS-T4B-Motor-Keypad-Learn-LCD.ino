struct Outputs {
  bool liftUp;
  bool liftDown;
  bool rightFwd;
  bool rightRev;
  bool leftFwd;
  bool leftRev;
};

#include <Arduino.h>
#include <Keypad.h>
#include <EEPROM.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <string.h>

#define Buzzer 5
#define ON HIGH
#define OFF LOW

LiquidCrystal_I2C lcd(0x27, 16, 2);

static void lcdClearRow(uint8_t row) {
  lcd.setCursor(0, row);
  for (uint8_t i = 0; i < 16; i++) lcd.print(' ');
}

static void lcdPrintCentered(uint8_t row, const char* text) {
  uint8_t len = (uint8_t)strlen(text);
  if (len > 16) len = 16;
  uint8_t col = (len >= 16) ? 0 : (uint8_t)((16 - len) / 2);
  lcdClearRow(row);
  lcd.setCursor(col, row);
  for (uint8_t i = 0; i < len; i++) lcd.print(text[i]);
}

static char lcdLast1[17] = "";
static char lcdLast2[17] = "";

static void lcdSetLines(const char* l1, const char* l2) {
  if (strncmp(lcdLast1, l1, 16) == 0 && strncmp(lcdLast2, l2, 16) == 0) return;
  strncpy(lcdLast1, l1, 16); lcdLast1[16] = '\0';
  strncpy(lcdLast2, l2, 16); lcdLast2[16] = '\0';
  lcdPrintCentered(0, lcdLast1);
  lcdPrintCentered(1, lcdLast2);
}

struct LcdToast {
  bool active;
  uint32_t untilMs;
  char l1[17];
  char l2[17];
};

static LcdToast toast = {false, 0, "", ""};

static void lcdToast(const char* l1, const char* l2, uint16_t ms) {
  toast.active = true;
  toast.untilMs = millis() + (uint32_t)ms;
  strncpy(toast.l1, l1, 16); toast.l1[16] = '\0';
  strncpy(toast.l2, l2, 16); toast.l2[16] = '\0';
  lcdSetLines(toast.l1, toast.l2);
}

const byte ROWS = 4;
const byte COLS = 3;

char keys[ROWS][COLS] = {
  {'1', '2', '3'},
  {'4', '5', '6'},
  {'7', '8', '9'},
  {'*', '0', '#'}
};

byte rowPins[ROWS] = {9, 8, 7, 6};
byte colPins[COLS] = {4, 3, 2};

Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

static const uint8_t PIN_CH1 = A0;
static const uint8_t PIN_CH2 = A1;
static const uint8_t PIN_CH3 = A2;

static const uint16_t PWM_MIN_US     = 1000;
static const uint16_t PWM_MAX_US     = 2000;
static const uint16_t PWM_NEUTRAL_US = 1500;

static const uint32_t PULSE_TIMEOUT_US = 40000UL;
static const uint16_t FAILSAFE_MS = 200;

static const int16_t TH_LOW  = 30;
static const int16_t TH_HIGH = 70;

#define ENA 11
#define ENB 12
#define IN1 30
#define IN2 31
#define IN3 32
#define IN4 33

#define LIFT_IN1 34
#define LIFT_IN2 35

static const uint8_t DRIVE_PWM_LOCK = 255;

static const uint8_t SLOT_MAGIC0 = 0xA5;
static const uint8_t SLOT_MAGIC1 = 0x5A;
static const uint8_t SLOT_FLAG_VALID = 0x01;

static const uint16_t EEPROM_GLOBAL_LEN = 64;
static const uint16_t EEPROM_SLOT_BASE = EEPROM_GLOBAL_LEN;
static const uint16_t EEPROM_SLOT_LEN  = 672;
static const uint16_t EEPROM_SLOT_HDR  = 16;
static const uint16_t EEPROM_STEP_BYTES = 3;
static const uint16_t MAX_STEPS = (EEPROM_SLOT_LEN - EEPROM_SLOT_HDR) / EEPROM_STEP_BYTES;

static inline uint16_t clampPulse(uint32_t us) {
  if (us < 800 || us > 2200) return PWM_NEUTRAL_US;
  return (uint16_t)us;
}

static inline int16_t pwmToPct0_100(uint16_t us) {
  if (us <= PWM_MIN_US) return 0;
  if (us >= PWM_MAX_US) return 100;
  int32_t num = (int32_t)(us - PWM_MIN_US) * 100L;
  int32_t den = (int32_t)(PWM_MAX_US - PWM_MIN_US);
  return (int16_t)(num / den);
}

static inline int8_t zoneFromPct(int16_t pct) {
  if (pct < TH_LOW)  return -1;
  if (pct > TH_HIGH) return +1;
  return 0;
}

static inline bool outputsEqual(const Outputs& a, const Outputs& b) {
  return a.liftUp == b.liftUp &&
         a.liftDown == b.liftDown &&
         a.rightFwd == b.rightFwd &&
         a.rightRev == b.rightRev &&
         a.leftFwd == b.leftFwd &&
         a.leftRev == b.leftRev;
}

static Outputs normalizeOutputs(Outputs o) {
  if (o.liftUp && o.liftDown) {
    o.liftUp = false;
    o.liftDown = false;
  }
  if (o.rightFwd && o.rightRev) {
    o.rightFwd = false;
    o.rightRev = false;
  }
  if (o.leftFwd && o.leftRev) {
    o.leftFwd = false;
    o.leftRev = false;
  }
  return o;
}

static void driveStop() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

static void applyDriveFromOutputs(const Outputs& raw) {
  const Outputs o = normalizeOutputs(raw);
  const bool anyDrive = (o.rightFwd || o.rightRev || o.leftFwd || o.leftRev);
  if (!anyDrive) {
    driveStop();
    return;
  }

  if (o.rightFwd)      {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  }
  else if (o.rightRev) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }
  else                 {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }

  if (o.leftFwd)       {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  }
  else if (o.leftRev)  {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }
  else                 {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
  }

  analogWrite(ENA, DRIVE_PWM_LOCK);
  analogWrite(ENB, DRIVE_PWM_LOCK);
}

static void liftStop() {
  digitalWrite(LIFT_IN1, LOW);
  digitalWrite(LIFT_IN2, LOW);
}

static void applyLiftFromOutputs(const Outputs& raw) {
  const Outputs o = normalizeOutputs(raw);
  if (o.liftUp) {
    digitalWrite(LIFT_IN1, HIGH);
    digitalWrite(LIFT_IN2, LOW);
  } else if (o.liftDown) {
    digitalWrite(LIFT_IN1, LOW);
    digitalWrite(LIFT_IN2, HIGH);
  } else {
    liftStop();
  }
}

static void applyAllFromOutputs(const Outputs& o) {
  applyLiftFromOutputs(o);
  applyDriveFromOutputs(o);
}

static void stopAll() {
  liftStop();
  driveStop();
}

static uint16_t lastGoodUs[3] = {PWM_NEUTRAL_US, PWM_NEUTRAL_US, PWM_NEUTRAL_US};
static uint32_t lastGoodMs[3] = {0, 0, 0};

static uint16_t readPulseUsWithHold(uint8_t idx, uint8_t pin) {
  uint32_t us = pulseIn(pin, HIGH, PULSE_TIMEOUT_US);
  if (us == 0) {
    uint32_t age = millis() - lastGoodMs[idx];
    if (age > FAILSAFE_MS) return PWM_NEUTRAL_US;
    return lastGoodUs[idx];
  }
  uint16_t clamped = clampPulse(us);
  lastGoodUs[idx] = clamped;
  lastGoodMs[idx] = millis();
  return lastGoodUs[idx];
}

static void printRaw(uint16_t us1, uint16_t us2, uint16_t us3) {
  Serial.print(F("RAW(us) CH1=")); Serial.print(us1);
  Serial.print(F(" CH2=")); Serial.print(us2);
  Serial.print(F(" CH3=")); Serial.println(us3);
}

static void printOutputs(int16_t ch1, int16_t ch2, int16_t ch3, const Outputs& o) {
  Serial.print(F("CH1=")); Serial.print(ch1);
  Serial.print(F(" CH2=")); Serial.print(ch2);
  Serial.print(F(" CH3=")); Serial.print(ch3);
  Serial.print(F(" | "));
  bool first = true;
  if (o.liftUp)   {
    Serial.print(F("LIFT_UP"));
    first = false;
  }
  if (o.liftDown) {
    if (!first) Serial.print(F(","));
    Serial.print(F("LIFT_DOWN"));
    first = false;
  }
  if (o.leftFwd)  {
    if (!first) Serial.print(F(","));
    Serial.print(F("L_FWD"));
    first = false;
  }
  if (o.leftRev)  {
    if (!first) Serial.print(F(","));
    Serial.print(F("L_REV"));
    first = false;
  }
  if (o.rightFwd) {
    if (!first) Serial.print(F(","));
    Serial.print(F("R_FWD"));
    first = false;
  }
  if (o.rightRev) {
    if (!first) Serial.print(F(","));
    Serial.print(F("R_REV"));
    first = false;
  }
  if (first) Serial.print(F("NEUTRAL"));
  Serial.print(F(" | PWM="));
  Serial.println((o.rightFwd || o.rightRev || o.leftFwd || o.leftRev) ? DRIVE_PWM_LOCK : 0);
}

static inline uint8_t maskFromOutputs(const Outputs& raw) {
  Outputs o = normalizeOutputs(raw);
  uint8_t m = 0;
  if (o.liftUp)   m |= 0x01;
  if (o.liftDown) m |= 0x02;
  if (o.rightFwd) m |= 0x04;
  if (o.rightRev) m |= 0x08;
  if (o.leftFwd)  m |= 0x10;
  if (o.leftRev)  m |= 0x20;
  return m;
}

static inline Outputs outputsFromMask(uint8_t m) {
  Outputs o;
  o.liftUp   = (m & 0x01) != 0;
  o.liftDown = (m & 0x02) != 0;
  o.rightFwd = (m & 0x04) != 0;
  o.rightRev = (m & 0x08) != 0;
  o.leftFwd  = (m & 0x10) != 0;
  o.leftRev  = (m & 0x20) != 0;
  return normalizeOutputs(o);
}

static inline uint16_t crc16_update(uint16_t crc, uint8_t data) {
  crc ^= (uint16_t)data << 8;
  for (uint8_t i = 0; i < 8; i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  return crc;
}

static uint16_t crcSteps(const uint8_t* masks, const uint16_t* dts, uint16_t count) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < count; i++) {
    uint16_t dt = dts[i];
    crc = crc16_update(crc, masks[i]);
    crc = crc16_update(crc, (uint8_t)(dt & 0xFF));
    crc = crc16_update(crc, (uint8_t)((dt >> 8) & 0xFF));
  }
  return crc;
}

static inline uint16_t slotBase(uint8_t slot1to6) {
  return (uint16_t)(EEPROM_SLOT_BASE + (uint16_t)(slot1to6 - 1) * EEPROM_SLOT_LEN);
}

static inline void eepromWriteU16(uint16_t addr, uint16_t v) {
  EEPROM.update(addr + 0, (uint8_t)(v & 0xFF));
  EEPROM.update(addr + 1, (uint8_t)((v >> 8) & 0xFF));
}

static inline void eepromWriteU32(uint16_t addr, uint32_t v) {
  EEPROM.update(addr + 0, (uint8_t)(v & 0xFF));
  EEPROM.update(addr + 1, (uint8_t)((v >> 8) & 0xFF));
  EEPROM.update(addr + 2, (uint8_t)((v >> 16) & 0xFF));
  EEPROM.update(addr + 3, (uint8_t)((v >> 24) & 0xFF));
}

static inline uint16_t eepromReadU16(uint16_t addr) {
  uint16_t lo = EEPROM.read(addr + 0);
  uint16_t hi = EEPROM.read(addr + 1);
  return (uint16_t)(lo | (hi << 8));
}

static inline uint32_t eepromReadU32(uint16_t addr) {
  uint32_t b0 = EEPROM.read(addr + 0);
  uint32_t b1 = EEPROM.read(addr + 1);
  uint32_t b2 = EEPROM.read(addr + 2);
  uint32_t b3 = EEPROM.read(addr + 3);
  return (uint32_t)(b0 | (b1 << 8) | (b2 << 16) | (b3 << 24));
}

static bool slotLoad(uint8_t slot, uint8_t* outMasks, uint16_t* outDts, uint16_t& outCount, uint32_t& outTotalMs) {
  outCount = 0;
  outTotalMs = 0;
  if (slot < 1 || slot > 6) return false;

  uint16_t base = slotBase(slot);
  uint8_t m0 = EEPROM.read(base + 0);
  uint8_t m1 = EEPROM.read(base + 1);
  uint8_t s  = EEPROM.read(base + 2);
  uint8_t fl = EEPROM.read(base + 3);

  if (m0 != SLOT_MAGIC0 || m1 != SLOT_MAGIC1) return false;
  if (s != slot) return false;
  if ((fl & SLOT_FLAG_VALID) == 0) return false;

  uint16_t count = eepromReadU16(base + 4);
  if (count == 0 || count > MAX_STEPS) return false;

  uint32_t totalMs = eepromReadU32(base + 6);
  uint16_t crcStored = eepromReadU16(base + 10);

  uint16_t addr = (uint16_t)(base + EEPROM_SLOT_HDR);
  for (uint16_t i = 0; i < count; i++) {
    uint8_t mk = EEPROM.read(addr + 0);
    uint16_t dt = (uint16_t)(EEPROM.read(addr + 1) | (EEPROM.read(addr + 2) << 8));
    outMasks[i] = mk;
    outDts[i] = dt;
    addr = (uint16_t)(addr + EEPROM_STEP_BYTES);
  }

  uint16_t crcCalc = crcSteps(outMasks, outDts, count);
  if (crcCalc != crcStored) return false;

  outCount = count;
  outTotalMs = totalMs;
  return true;
}

static bool slotSave(uint8_t slot, const uint8_t* masks, const uint16_t* dts, uint16_t count) {
  if (slot < 1 || slot > 6) return false;
  if (count == 0 || count > MAX_STEPS) return false;

  uint32_t totalMs = 0;
  for (uint16_t i = 0; i < count; i++) totalMs += (uint32_t)dts[i];

  uint16_t crc = crcSteps(masks, dts, count);
  uint16_t base = slotBase(slot);

  EEPROM.update(base + 0, SLOT_MAGIC0);
  EEPROM.update(base + 1, SLOT_MAGIC1);
  EEPROM.update(base + 2, slot);
  EEPROM.update(base + 3, SLOT_FLAG_VALID);
  eepromWriteU16(base + 4, count);
  eepromWriteU32(base + 6, totalMs);
  eepromWriteU16(base + 10, crc);
  EEPROM.update(base + 12, 0);
  EEPROM.update(base + 13, 0);
  EEPROM.update(base + 14, 0);
  EEPROM.update(base + 15, 0);

  uint16_t addr = (uint16_t)(base + EEPROM_SLOT_HDR);
  for (uint16_t i = 0; i < count; i++) {
    uint16_t dt = dts[i];
    EEPROM.update(addr + 0, masks[i]);
    EEPROM.update(addr + 1, (uint8_t)(dt & 0xFF));
    EEPROM.update(addr + 2, (uint8_t)((dt >> 8) & 0xFF));
    addr = (uint16_t)(addr + EEPROM_STEP_BYTES);
  }

  return true;
}

static uint32_t buzzerOffAtMs = 0;

static void buzzerOn(uint16_t ms) {
  digitalWrite(Buzzer, ON);
  buzzerOffAtMs = millis() + (uint32_t)ms;
}

static void buzzerUpdate() {
  if (buzzerOffAtMs != 0 && (int32_t)(millis() - buzzerOffAtMs) >= 0) {
    digitalWrite(Buzzer, OFF);
    buzzerOffAtMs = 0;
  }
}

enum Mode : uint8_t { MODE_IDLE = 0, MODE_ARM = 1, MODE_RECORD = 2, MODE_PLAY = 3, MODE_MANUAL = 4 };

static Mode mode = MODE_IDLE;
static uint8_t selectedSlot = 0;

static uint8_t recMasks[MAX_STEPS];
static uint16_t recDts[MAX_STEPS];
static uint16_t recCount = 0;
static uint8_t recCurMask = 0;
static uint32_t recStepStartMs = 0;

static uint8_t playMasks[MAX_STEPS];
static uint16_t playDts[MAX_STEPS];
static uint16_t playCount = 0;
static uint16_t playIdx = 0;
static uint32_t playStepEndMs = 0;

static Outputs lastOutPrinted = {false, false, false, false, false, false};
static uint16_t lastUs1 = 0, lastUs2 = 0, lastUs3 = 0;

static void lcdRenderState() {
  if (toast.active) {
    if ((int32_t)(millis() - toast.untilMs) < 0) {
      lcdSetLines(toast.l1, toast.l2);
      return;
    } else {
      toast.active = false;
    }
  }

  char l1[17];
  char l2[17];

  if (mode == MODE_IDLE) {
    if (selectedSlot == 0) {
      strncpy(l1, "SELECT 1-6", 16); l1[16] = '\0';
      strncpy(l2, "*ARM #PLY 0RC", 16); l2[16] = '\0';
    } else {
      snprintf(l1, sizeof(l1), "SLOT %u READY", selectedSlot);
      strncpy(l2, "*ARM #PLY 0RC", 16); l2[16] = '\0';
    }
  } else if (mode == MODE_ARM) {
    snprintf(l1, sizeof(l1), "ARM SLOT %u", selectedSlot);
    strncpy(l2, "*START #CAN 0RC", 16); l2[16] = '\0';
  } else if (mode == MODE_RECORD) {
    snprintf(l1, sizeof(l1), "REC SLOT %u", selectedSlot);
    strncpy(l2, "*STOP & SAVE", 16); l2[16] = '\0';
  } else if (mode == MODE_PLAY) {
    snprintf(l1, sizeof(l1), "PLAY SLOT %u", selectedSlot);
    strncpy(l2, "*ABORT 0RC", 16); l2[16] = '\0';
  } else {
    if (selectedSlot == 0) snprintf(l1, sizeof(l1), "MANUAL RC");
    else snprintf(l1, sizeof(l1), "MANUAL SLOT %u", selectedSlot);
    strncpy(l2, "0 EXIT", 16); l2[16] = '\0';
  }

  lcdSetLines(l1, l2);
}

static void modeToIdle() {
  mode = MODE_IDLE;
  stopAll();
  Serial.println(F("[STATE] IDLE"));
  lcdRenderState();
}

static void modeToArm() {
  mode = MODE_ARM;
  stopAll();
  Serial.print(F("[STATE] ARM slot=")); Serial.println(selectedSlot);
  lcdRenderState();
}

static void modeToManual() {
  mode = MODE_MANUAL;
  lastOutPrinted = {false, false, false, false, false, false};
  lastUs1 = lastUs2 = lastUs3 = 0;
  Serial.println(F("[STATE] MANUAL RC"));
  lcdRenderState();
}

static void recordPush(uint8_t mask, uint16_t dt) {
  if (recCount >= MAX_STEPS) return;
  if (dt == 0) dt = 1;
  recMasks[recCount] = mask;
  recDts[recCount] = dt;
  recCount++;
}

static void recordStart(uint8_t initialMask) {
  recCount = 0;
  recCurMask = initialMask;
  recStepStartMs = millis();
  mode = MODE_RECORD;
  lastOutPrinted = {false, false, false, false, false, false};
  lastUs1 = lastUs2 = lastUs3 = 0;
  Serial.print(F("[STATE] RECORD slot=")); Serial.println(selectedSlot);
  lcdRenderState();
}

static void recordUpdate(uint8_t curMask) {
  uint32_t now = millis();
  if (curMask != recCurMask) {
    uint32_t dt32 = now - recStepStartMs;
    if (dt32 > 60000UL) dt32 = 60000UL;
    recordPush(recCurMask, (uint16_t)dt32);
    recCurMask = curMask;
    recStepStartMs = now;
  }
}

static void recordStopAndSave() {
  uint32_t now = millis();
  uint32_t dt32 = now - recStepStartMs;
  if (dt32 > 60000UL) dt32 = 60000UL;
  recordPush(recCurMask, (uint16_t)dt32);

  stopAll();

  Serial.print(F("[REC] STOP slot=")); Serial.print(selectedSlot);
  Serial.print(F(" steps=")); Serial.println(recCount);

  bool ok = slotSave(selectedSlot, recMasks, recDts, recCount);
  if (ok) {
    Serial.println(F("[EEPROM] SAVE OK"));
    char t1[17], t2[17];
    snprintf(t1, sizeof(t1), "SAVED SLOT %u", selectedSlot);
    snprintf(t2, sizeof(t2), "STEPS:%u", recCount);
    lcdToast(t1, t2, 1200);
    buzzerOn(200);
  } else {
    Serial.println(F("[EEPROM] SAVE FAIL"));
    lcdToast("EEPROM SAVE", "FAILED", 1200);
    buzzerOn(700);
  }

  modeToIdle();
}

static bool computeRcOnce(Outputs& out, int16_t& p1, int16_t& p2, int16_t& p3, uint16_t& u1, uint16_t& u2, uint16_t& u3) {
  u1 = readPulseUsWithHold(0, PIN_CH1);
  u2 = readPulseUsWithHold(1, PIN_CH2);
  u3 = readPulseUsWithHold(2, PIN_CH3);

  p1 = pwmToPct0_100(u1);
  p2 = pwmToPct0_100(u2);
  p3 = pwmToPct0_100(u3);

  int8_t zSteer = zoneFromPct(p1);
  int8_t zMove  = zoneFromPct(p2);
  int8_t zLift  = zoneFromPct(p3);

  Outputs o;
  o.liftUp = o.liftDown = false;
  o.rightFwd = o.rightRev = false;
  o.leftFwd  = o.leftRev  = false;

  if (zLift == -1) o.liftUp = true;
  else if (zLift == +1) o.liftDown = true;

  if (zMove == 0 && zSteer == 0) {
  } else if (zMove == -1) {
    if (zSteer == 0) {
      o.leftFwd = true;
      o.rightFwd = true;
    }
    else if (zSteer == -1) {
      o.rightFwd = true;
    }
    else {
      o.leftFwd = true;
    }
  } else if (zMove == +1) {
    if (zSteer == 0) {
      o.leftRev = true;
      o.rightRev = true;
    }
    else if (zSteer == -1) {
      o.rightRev = true;
    }
    else {
      o.leftRev = true;
    }
  } else {
    if (zSteer == -1) {
      o.leftRev = true;
      o.rightFwd = true;
    }
    else if (zSteer == +1) {
      o.leftFwd = true;
      o.rightRev = true;
    }
  }

  out = normalizeOutputs(o);
  return true;
}

static void playStart() {
  uint32_t totalMs = 0;
  uint16_t cnt = 0;

  bool ok = slotLoad(selectedSlot, playMasks, playDts, cnt, totalMs);
  if (!ok) {
    Serial.print(F("[PLAY] slot=")); Serial.print(selectedSlot); Serial.println(F(" INVALID/EMPTY"));
    char t1[17], t2[17];
    snprintf(t1, sizeof(t1), "SLOT %u EMPTY", selectedSlot);
    strncpy(t2, "NO DATA", 16); t2[16] = '\0';
    lcdToast(t1, t2, 1200);
    buzzerOn(450);
    modeToIdle();
    return;
  }

  playCount = cnt;
  playIdx = 0;

  mode = MODE_PLAY;

  Outputs o0 = outputsFromMask(playMasks[0]);
  applyAllFromOutputs(o0);

  uint16_t dt0 = playDts[0];
  if (dt0 == 0) dt0 = 1;
  playStepEndMs = millis() + (uint32_t)dt0;

  Serial.print(F("[STATE] PLAY slot=")); Serial.print(selectedSlot);
  Serial.print(F(" steps=")); Serial.print(playCount);
  Serial.print(F(" total=")); Serial.print(totalMs);
  Serial.println(F("ms"));

  buzzerOn(150);
  lcdRenderState();
}

static void playUpdate() {
  uint32_t now = millis();
  if ((int32_t)(now - playStepEndMs) < 0) return;

  playIdx++;
  if (playIdx >= playCount) {
    Serial.println(F("[PLAY] DONE"));
    lcdToast("PLAY DONE", "WAITING", 900);
    modeToIdle();
    return;
  }

  Outputs o = outputsFromMask(playMasks[playIdx]);
  applyAllFromOutputs(o);

  uint16_t dt = playDts[playIdx];
  if (dt == 0) dt = 1;
  playStepEndMs = now + (uint32_t)dt;
}

static void rcApplyAndDebug(const Outputs& out, int16_t pctCH1, int16_t pctCH2, int16_t pctCH3, uint16_t us1, uint16_t us2, uint16_t us3) {
  int16_t d1 = (int16_t)us1 - (int16_t)lastUs1; if (d1 < 0) d1 = -d1;
  int16_t d2 = (int16_t)us2 - (int16_t)lastUs2; if (d2 < 0) d2 = -d2;
  int16_t d3 = (int16_t)us3 - (int16_t)lastUs3; if (d3 < 0) d3 = -d3;
  if (d1 > 3 || d2 > 3 || d3 > 3) {
    lastUs1 = us1; lastUs2 = us2; lastUs3 = us3;
    printRaw(us1, us2, us3);
  }

  applyAllFromOutputs(out);

  if (!outputsEqual(out, lastOutPrinted)) {
    lastOutPrinted = out;
    printOutputs(pctCH1, pctCH2, pctCH3, out);
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(Buzzer, OUTPUT);
  digitalWrite(Buzzer, OFF);

  lcd.begin();
  lcd.backlight();
  lcdSetLines("LEARN ROBOT", "READY");

  pinMode(PIN_CH1, INPUT);
  pinMode(PIN_CH2, INPUT);
  pinMode(PIN_CH3, INPUT);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(LIFT_IN1, OUTPUT);
  pinMode(LIFT_IN2, OUTPUT);

  stopAll();

  lastGoodMs[0] = lastGoodMs[1] = lastGoodMs[2] = millis();

  Serial.println();
  Serial.println(F("=== MEGA KEYPAD LEARN + LCD (EEPROM 6 slots) ==="));
  Serial.print(F("MAX_STEPS/slot=")); Serial.println(MAX_STEPS);

  modeToIdle();
}

void loop() {
  buzzerUpdate();
  lcdRenderState();

  char key = keypad.getKey();
  if (key) {
    Serial.print(F("[KEY] ")); Serial.println(key);
    buzzerOn(80);

    if (key >= '1' && key <= '6') {
      selectedSlot = (uint8_t)(key - '0');
      Serial.print(F("[SEL] slot=")); Serial.println(selectedSlot);
      if (mode == MODE_RECORD) {
        lcdToast("REC ACTIVE", "PRESS *", 900);
        buzzerOn(200);
      } else if (mode == MODE_PLAY) {
        lcdToast("PLAY ACTIVE", "PRESS *", 900);
        buzzerOn(200);
      } else {
        lcdRenderState();
      }
    } else if (key == '0') {
      if (mode == MODE_RECORD) {
        lcdToast("REC ACTIVE", "0 DISABLED", 900);
        buzzerOn(200);
      } else if (mode == MODE_MANUAL) {
        Serial.println(F("[MANUAL] OFF"));
        lcdToast("MANUAL OFF", "WAITING", 700);
        buzzerOn(150);
        modeToIdle();
      } else {
        if (mode == MODE_PLAY) {
          Serial.println(F("[PLAY] ABORT -> MANUAL"));
          lcdToast("PLAY ABORT", "MANUAL RC", 700);
          buzzerOn(150);
          modeToManual();
        } else if (mode == MODE_ARM) {
          Serial.println(F("[ARM] CANCEL -> MANUAL"));
          lcdToast("ARM CANCEL", "MANUAL RC", 700);
          buzzerOn(150);
          modeToManual();
        } else {
          Serial.println(F("[MANUAL] ON"));
          lcdToast("MANUAL RC", "0 EXIT", 700);
          buzzerOn(150);
          modeToManual();
        }
      }
    } else if (key == '*') {
      if (mode == MODE_IDLE) {
        if (selectedSlot == 0) {
          Serial.println(F("[ERR] select slot 1-6 first"));
          lcdToast("SELECT SLOT", "1-6 FIRST", 900);
          buzzerOn(500);
        } else {
          modeToArm();
          buzzerOn(150);
        }
      } else if (mode == MODE_ARM) {
        Outputs out;
        int16_t p1, p2, p3;
        uint16_t u1, u2, u3;
        computeRcOnce(out, p1, p2, p3, u1, u2, u3);
        applyAllFromOutputs(out);
        uint8_t mk = maskFromOutputs(out);
        recordStart(mk);
        buzzerOn(200);
      } else if (mode == MODE_RECORD) {
        recordStopAndSave();
      } else if (mode == MODE_PLAY) {
        Serial.println(F("[PLAY] ABORT"));
        lcdToast("PLAY ABORT", "WAITING", 700);
        buzzerOn(200);
        modeToIdle();
      } else {
        lcdToast("MANUAL MODE", "PRESS 0", 900);
        buzzerOn(200);
      }
    } else if (key == '#') {
      if (mode == MODE_IDLE) {
        if (selectedSlot == 0) {
          Serial.println(F("[ERR] select slot 1-6 first"));
          lcdToast("SELECT SLOT", "1-6 FIRST", 900);
          buzzerOn(500);
        } else {
          playStart();
        }
      } else if (mode == MODE_ARM) {
        Serial.println(F("[ARM] CANCEL"));
        lcdToast("ARM CANCEL", "WAITING", 700);
        buzzerOn(120);
        modeToIdle();
      } else if (mode == MODE_MANUAL) {
        lcdToast("MANUAL MODE", "PRESS 0", 900);
        buzzerOn(200);
      }
    }
  }

  if (mode == MODE_PLAY) {
    playUpdate();
    return;
  }

  if (mode == MODE_RECORD || mode == MODE_MANUAL) {
    Outputs out;
    int16_t pctCH1, pctCH2, pctCH3;
    uint16_t us1, us2, us3;
    computeRcOnce(out, pctCH1, pctCH2, pctCH3, us1, us2, us3);

    rcApplyAndDebug(out, pctCH1, pctCH2, pctCH3, us1, us2, us3);

    if (mode == MODE_RECORD) {
      uint8_t mk = maskFromOutputs(out);
      recordUpdate(mk);

      if (recCount >= MAX_STEPS) {
        Serial.println(F("[REC] FULL -> AUTO STOP"));
        lcdToast("REC FULL", "AUTO SAVE", 900);
        recordStopAndSave();
      }
    }
    return;
  }

  stopAll();
}
