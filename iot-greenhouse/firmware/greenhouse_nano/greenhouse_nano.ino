// Greenhouse controller — Arduino Nano side (16x2 LCD, pump/fan relays, roof vent servo).
// Hardened revision. Receives checksummed lines from the ESP32 on hardware RX0 at 9600 baud.
// NOTE: RX0 is shared with the USB-serial chip. Disconnect the ESP32 TX wire while uploading,
// and remember that anything typed into the USB serial monitor reaches the parser (the
// checksum rejects accidental input; it is integrity protection, not authentication).
#include <LiquidCrystal.h>
#include <Servo.h>
#include <stdlib.h>
#include <string.h>

// ---------------------------------------------------------------- Pins
const uint8_t LCD_RS = 12, LCD_E = 11, LCD_D4 = 5, LCD_D5 = 4, LCD_D6 = 3, LCD_D7 = 2;
const uint8_t PUMP_RELAY_PIN = 6;
const uint8_t FAN_RELAY_PIN  = 8;
const uint8_t SERVO_PIN      = 9;
const bool    RELAY_ACTIVE_LOW = true;

// ---------------------------------------------------------------- Protocol / timing
const uint32_t UART_BAUD          = 9600;
const uint8_t  RX_MAX_LEN         = 64;
const uint8_t  SENSOR_FIELDS      = 8;
const uint32_t LINK_TIMEOUT_MS    = 10000;   // ESP32 sends every 2 s; 5 missed frames = link lost
const uint32_t SERVO_DETACH_MS    = 500;
const uint32_t PAGE_INTERVAL_MS   = 3000;
const uint8_t  PAGE_COUNT         = 4;
const int      GAS_ALERT_RAW      = 2000;
const int      TEMP_INVALID       = -127;    // ESP32 sentinel: DHT read failed
const char     DEG                = (char)223;  // HD44780 degree symbol

LiquidCrystal lcd(LCD_RS, LCD_E, LCD_D4, LCD_D5, LCD_D6, LCD_D7);
Servo ventServo;

// ---------------------------------------------------------------- State
struct SensorData { int temp, hum, soil, water, gas, pir, fire, light; };
SensorData sensors = {0, 0, 0, 0, 0, 0, 0, 0};
bool sensorsValid = false;

int pumpState = 0, fanState = 0, servoAngle = 0;
int lastPumpState = -1, lastFanState = -1, lastServoAngle = -1;

uint32_t servoMoveStartMs = 0;
bool     servoMoving = false;

uint32_t lastActMs = 0;
bool     linkLost = true;      // relays stay OFF until the first valid ACT frame arrives

char    rxBuf[RX_MAX_LEN + 1];
uint8_t rxLen = 0;
bool    rxOverflow = false;

uint32_t lastPageMs = 0;
uint8_t  currentPage = 0;

void updateDisplay();

// ---------------------------------------------------------------- Actuators
void setRelay(uint8_t pin, bool on) {
  digitalWrite(pin, (on != RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

void applyActuators() {
  if (pumpState != lastPumpState) { setRelay(PUMP_RELAY_PIN, pumpState == 1); lastPumpState = pumpState; }
  if (fanState  != lastFanState)  { setRelay(FAN_RELAY_PIN,  fanState  == 1); lastFanState  = fanState;  }

  if (servoAngle != lastServoAngle) {
    if (!ventServo.attached()) ventServo.attach(SERVO_PIN);
    ventServo.write(servoAngle);
    lastServoAngle   = servoAngle;
    servoMoveStartMs = millis();
    servoMoving      = true;
  }
}

// ---------------------------------------------------------------- Parsing
uint8_t hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return 0xFF;
}

// Verifies the "*XX" XOR checksum and cuts it off. Returns false for corrupt or partial lines.
bool verifyAndStrip(char* line) {
  char* star = strrchr(line, '*');
  if (star == nullptr || strlen(star) != 3) return false;
  uint8_t hi = hexNibble(star[1]), lo = hexNibble(star[2]);
  if (hi == 0xFF || lo == 0xFF) return false;
  uint8_t cs = 0;
  for (char* p = line; p < star; ++p) cs ^= (uint8_t)*p;
  if (cs != (uint8_t)((hi << 4) | lo)) return false;
  *star = '\0';
  return true;
}

// Strict integer field parser: rejects empty fields, trailing junk and out-of-range values.
// String::toInt() turned "garbage" into 0, which is a valid relay command.
bool parseIntList(const char* s, int* out, uint8_t expected) {
  const char* p = s;
  for (uint8_t i = 0; i < expected; i++) {
    char* end;
    long v = strtol(p, &end, 10);
    if (end == p || v < -32768 || v > 32767) return false;   // empty field or overflow
    out[i] = (int)v;
    if (i == expected - 1) return *end == '\0';              // exact field count, no trailing junk
    if (*end != ',') return false;
    p = end + 1;
  }
  return false;
}

bool inRange(int v, int lo, int hi) { return v >= lo && v <= hi; }

void handleLine(char* line) {
  if (!verifyAndStrip(line)) return;   // drop silently: the next frame is at most 2 s away

  if (strncmp(line, "ACT:", 4) == 0) {
    int v[3];
    if (!parseIntList(line + 4, v, 3)) return;
    if (!inRange(v[0], 0, 1) || !inRange(v[1], 0, 1) || !inRange(v[2], 0, 180)) return;
    pumpState = v[0]; fanState = v[1]; servoAngle = v[2];
    lastActMs = millis();
    linkLost  = false;
    applyActuators();
    return;
  }

  int v[SENSOR_FIELDS];
  if (!parseIntList(line, v, SENSOR_FIELDS)) return;
  if (!(v[0] == TEMP_INVALID || inRange(v[0], -40, 125)) || !inRange(v[1], 0, 100) ||
      !inRange(v[2], 0, 100) || !inRange(v[3], 0, 100) || !inRange(v[4], 0, 4095) ||
      !inRange(v[5], 0, 1)   || !inRange(v[6], 0, 1)   || !inRange(v[7], 0, 100)) return;

  sensors = { v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7] };
  sensorsValid = true;
  updateDisplay();
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      // A line that overflowed is discarded WHOLE. The original reset the buffer mid-line and then
      // parsed the tail as if it were a complete packet.
      if (!rxOverflow && rxLen > 0) { rxBuf[rxLen] = '\0'; handleLine(rxBuf); }
      rxLen = 0; rxOverflow = false;
    } else if (rxLen < RX_MAX_LEN) {
      rxBuf[rxLen++] = c;
    } else {
      rxOverflow = true;
    }
  }
}

// ---------------------------------------------------------------- Display
// Writes a full 16-char row padded with spaces: no lcd.clear(), so no flicker every 2 s.
void printRow(uint8_t row, const char* text) {
  char padded[17];
  snprintf(padded, sizeof padded, "%-16s", text);
  lcd.setCursor(0, row);
  lcd.print(padded);
}

void updateDisplay() {
  char r0[17], r1[17];

  if (linkLost) {
    printRow(0, sensorsValid ? "!! LINK LOST !!" : "GREENHOUSE CTRL");
    printRow(1, sensorsValid ? "Relays OFF" : "Waiting ESP32...");
    return;
  }
  if (!sensorsValid) {
    printRow(0, "GREENHOUSE CTRL");
    printRow(1, "Waiting ESP32...");
    return;
  }

  if (sensors.fire == 1 || sensors.gas > GAS_ALERT_RAW) {
    printRow(0, sensors.fire == 1 ? "!! FIRE ALERT !!" : "! HIGH GAS/AIR !");
    snprintf(r1, sizeof r1, "Gas:%d Fire:%s", sensors.gas, sensors.fire == 1 ? "YES" : "NO");
    printRow(1, r1);
    return;
  }

  const char* lightTag = sensors.light > 65 ? "(BRT)" : (sensors.light > 25 ? "(MOD)" : "(DRK)");
  switch (currentPage) {
    case 0:
      if (sensors.temp == TEMP_INVALID) snprintf(r0, sizeof r0, "T:--%cC  H:--%%", DEG);
      else snprintf(r0, sizeof r0, "T:%d%cC  H:%d%%", sensors.temp, DEG, sensors.hum);
      snprintf(r1, sizeof r1, "Light: %d%% %s", sensors.light, lightTag);
      break;
    case 1:
      snprintf(r0, sizeof r0, "Soil: %d%% %s",  sensors.soil,  sensors.soil  < 30 ? "(DRY)" : "(OK)");
      snprintf(r1, sizeof r1, "Water: %d%% %s", sensors.water, sensors.water < 30 ? "(LOW)" : "(OK)");
      break;
    case 2:
      snprintf(r0, sizeof r0, "Gas ADC: %d", sensors.gas);
      snprintf(r1, sizeof r1, "Motion: %s", sensors.pir == 1 ? "DETECTED" : "CLEAR");
      break;
    default:
      snprintf(r0, sizeof r0, "Pmp:%s Fan:%s", pumpState ? "ON " : "OFF", fanState ? "ON" : "OFF");
      snprintf(r1, sizeof r1, "Roof Vent: %d%c", servoAngle, DEG);
      break;
  }
  printRow(0, r0);
  printRow(1, r1);
}

// ---------------------------------------------------------------- Setup / loop
void setup() {
  // Write the OFF level before pinMode(OUTPUT). For active-LOW relays this latches HIGH first,
  // so the relays never click on during boot.
  setRelay(PUMP_RELAY_PIN, false);
  setRelay(FAN_RELAY_PIN, false);
  pinMode(PUMP_RELAY_PIN, OUTPUT);
  pinMode(FAN_RELAY_PIN, OUTPUT);
  lastPumpState = 0; lastFanState = 0;

  Serial.begin(UART_BAUD);
  lcd.begin(16, 2);
  applyActuators();   // moves the vent to its 0° start position
  updateDisplay();
}

void loop() {
  pollSerial();

  // Failsafe: if the ESP32 crashes, reboots or the wire falls off, stop the pump and fan. In the
  // original they kept their last state forever, so a pump left ON would flood the greenhouse.
  if (!linkLost && millis() - lastActMs > LINK_TIMEOUT_MS) {
    linkLost = true;
    pumpState = 0; fanState = 0;      // the vent stays where it is: neither position is always safe
    applyActuators();
    updateDisplay();
  }

  if (servoMoving && millis() - servoMoveStartMs >= SERVO_DETACH_MS) {
    ventServo.detach();               // removes holding jitter/hum once the vent is in position
    servoMoving = false;
  }

  bool alertActive = sensorsValid && (sensors.fire == 1 || sensors.gas > GAS_ALERT_RAW);
  if (sensorsValid && !linkLost && !alertActive && millis() - lastPageMs >= PAGE_INTERVAL_MS) {
    lastPageMs = millis();
    currentPage = (currentPage + 1) % PAGE_COUNT;
    updateDisplay();
  }
}
