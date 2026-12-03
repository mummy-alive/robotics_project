// 하드웨어 점검용 펌웨어 (ESP32 Dev Module): LCD, 서보, 버튼을 한 번에 테스트한다.
// PC 쪽 짝: tools/hw_test.py
//
// 게임용 펌웨어(halligalli_mcu)와 다른 점
//   - 부팅할 때 서보를 움직이지 않는다. 명령을 받기 전까지 신호를 내지 않는다.
//   - 버튼은 선착 판정 없이 눌림/뗌을 그대로 알린다.
//
// 시리얼 (115200 baud, 줄 단위 ASCII)
//   PC -> MCU : "SERVO n"         서보를 n도로 이동            -> "ANGLE n"
//   PC -> MCU : "SERVO OFF"       서보 신호 끔 (힘 풀림)       -> "SERVO OFF"
//   PC -> MCU : "DUMP 닫힘 열림"  열림 -> 2초 -> 닫힘          -> "DONE"
//   PC -> MCU : "SCORE a b"       LCD 점수 표시
//   PC -> MCU : "LCD"             LCD 다시 찾고 초기화         -> "LCD 0x27" / "LCD NOT FOUND"
//   MCU -> PC : "BTN1 DOWN" / "BTN1 UP" / "BTN2 DOWN" / "BTN2 UP"
//
// 배선: 버튼 D14(AI), D26(인간) - GND / 서보 신호 D32 / LCD SDA D21, SCL D22, VCC VIN(5V)

#include <Arduino.h>
#include <Wire.h>

const int BUTTON_PINS[2] = {14, 26};
const int SERVO_PIN = 32;
const int LCD_SDA_PIN = 21;
const int LCD_SCL_PIN = 22;
const int LCD_COLS = 16;

const unsigned long OPEN_HOLD_MS = 2000;
const unsigned long SERVO_TRAVEL_MS = 500;
const unsigned long DEBOUNCE_MS = 20;

const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2400;
const int SERVO_FREQ = 50;
const int SERVO_RES_BITS = 16;
const int SERVO_CHANNEL = 0;  // arduino-esp32 core 2.x에서만 사용

// ---------------------------------------------------------------- 서보
void servoDuty(uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(SERVO_CHANNEL, duty);
#endif
}

void servoWrite(int angle) {
  long us = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  servoDuty((uint32_t)((us * ((1L << SERVO_RES_BITS) - 1)) / (1000000L / SERVO_FREQ)));
}

void servoOff() { servoDuty(0); }  // 펄스를 끊으면 서보가 힘을 푼다

void servoBegin() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SERVO_PIN, SERVO_FREQ, SERVO_RES_BITS);
#else
  ledcSetup(SERVO_CHANNEL, SERVO_FREQ, SERVO_RES_BITS);
  ledcAttachPin(SERVO_PIN, SERVO_CHANNEL);
#endif
  servoOff();
}

// ---------------------------------------------------------------- 덤프 동작 테스트
enum DumpPhase { DUMP_IDLE, DUMP_OPEN, DUMP_CLOSING };
DumpPhase dumpPhase = DUMP_IDLE;
unsigned long dumpPhaseStart = 0;
int dumpCloseAngle = 0;

void dumpStart(int closeAngle, int openAngle) {
  dumpCloseAngle = closeAngle;
  servoWrite(openAngle);
  dumpPhase = DUMP_OPEN;
  dumpPhaseStart = millis();
}

void dumpUpdate() {
  unsigned long now = millis();
  if (dumpPhase == DUMP_OPEN && now - dumpPhaseStart >= OPEN_HOLD_MS) {
    servoWrite(dumpCloseAngle);
    dumpPhase = DUMP_CLOSING;
    dumpPhaseStart = now;
  } else if (dumpPhase == DUMP_CLOSING && now - dumpPhaseStart >= SERVO_TRAVEL_MS) {
    dumpPhase = DUMP_IDLE;
    Serial.println("DONE");
  }
}

// ---------------------------------------------------------------- 버튼
bool buttonDown[2] = {false, false};
unsigned long buttonChangedAt[2] = {0, 0};

void buttonsBegin() {
  for (int i = 0; i < 2; i++) {
    pinMode(BUTTON_PINS[i], INPUT_PULLUP);
    buttonDown[i] = digitalRead(BUTTON_PINS[i]) == LOW;
    // 안 누른 상태에서 DOWN으로 나오면 배선이 가정(핀 - 버튼 - GND)과 다른 것이다.
    Serial.print("BTN");
    Serial.print(i + 1);
    Serial.println(buttonDown[i] ? " DOWN (boot)" : " UP (boot)");
  }
}

void buttonsUpdate() {
  unsigned long now = millis();
  for (int i = 0; i < 2; i++) {
    bool down = digitalRead(BUTTON_PINS[i]) == LOW;
    if (down != buttonDown[i] && now - buttonChangedAt[i] >= DEBOUNCE_MS) {
      buttonDown[i] = down;
      buttonChangedAt[i] = now;
      Serial.print("BTN");
      Serial.print(i + 1);
      Serial.println(down ? " DOWN" : " UP");
    }
  }
}

// ---------------------------------------------------------------- LCD (HD44780 + PCF8574)
const uint8_t LCD_RS = 0x01;
const uint8_t LCD_EN = 0x04;
const uint8_t LCD_BACKLIGHT = 0x08;

uint8_t lcdAddr = 0;  // 0이면 LCD를 찾지 못함

void lcdExpanderWrite(uint8_t data) {
  Wire.beginTransmission(lcdAddr);
  Wire.write(data | LCD_BACKLIGHT);
  Wire.endTransmission();
}

void lcdWriteNibble(uint8_t data) {
  lcdExpanderWrite(data);  // RS와 데이터를 먼저 안정시킨 뒤 EN을 올렸다 내린다
  lcdExpanderWrite(data | LCD_EN);
  delayMicroseconds(1);
  lcdExpanderWrite(data);
  delayMicroseconds(50);
}

void lcdSend(uint8_t value, uint8_t mode) {
  lcdWriteNibble((value & 0xF0) | mode);
  lcdWriteNibble(((value << 4) & 0xF0) | mode);
}

void lcdCommand(uint8_t value) { lcdSend(value, 0); }

void lcdPrintRow(int row, const char *text) {
  lcdCommand(0x80 | (row == 0 ? 0x00 : 0x40));
  for (const char *p = text; *p != '\0'; p++) lcdSend((uint8_t)*p, LCD_RS);
}

void lcdShowScore(int left, int right) {
  if (lcdAddr == 0) {
    Serial.println("LCD NOT FOUND");
    return;
  }
  char row[LCD_COLS + 1];
  int half = (LCD_COLS - 3) / 2;
  snprintf(row, sizeof(row), "%*d : %-*d", half, left, LCD_COLS - 3 - half, right);
  lcdPrintRow(1, row);
}

bool wireStarted = false;

// 주어진 핀으로 I2C를 열고 버스의 모든 장치를 찾아 알려준다.
// LCD 백팩(0x20~0x27 또는 0x38~0x3F)을 찾으면 그 주소를, 없으면 0을 돌려준다.
uint8_t i2cScan(int sdaPin, int sclPin) {
  if (wireStarted) Wire.end();
  Wire.begin(sdaPin, sclPin);
  wireStarted = true;
  uint8_t found = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) continue;
    Serial.print("I2C 0x");
    Serial.println(addr, HEX);
    if (found == 0 && ((addr >= 0x20 && addr <= 0x27) || (addr >= 0x38 && addr <= 0x3F))) {
      found = addr;
    }
  }
  return found;
}

void lcdBegin() {
  lcdAddr = 0;
  if (wireStarted) { Wire.end(); wireStarted = false; }

  // 1) 아무도 통신하지 않을 때 두 선은 HIGH여야 한다. LOW면 선이 GND에 닿았거나 장치가 붙잡고 있는 것.
  pinMode(LCD_SDA_PIN, INPUT_PULLUP);
  pinMode(LCD_SCL_PIN, INPUT_PULLUP);
  delay(2);
  Serial.print("LINES D21=");
  Serial.print(digitalRead(LCD_SDA_PIN) ? "HIGH" : "LOW");
  Serial.print(" D22=");
  Serial.println(digitalRead(LCD_SCL_PIN) ? "HIGH" : "LOW");

  // 2) 통신 도중 리셋되어 장치가 SDA를 붙잡고 있을 수 있으니 클럭을 9번 흘려 풀어준다.
  pinMode(LCD_SCL_PIN, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) {
    digitalWrite(LCD_SCL_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(LCD_SCL_PIN, HIGH);
    delayMicroseconds(10);
  }
  pinMode(LCD_SCL_PIN, INPUT_PULLUP);

  // 3) 정해진 배선으로 찾고, 없으면 SDA/SCL이 바뀌어 꽂힌 경우도 찾아본다.
  lcdAddr = i2cScan(LCD_SDA_PIN, LCD_SCL_PIN);
  if (lcdAddr == 0) {
    lcdAddr = i2cScan(LCD_SCL_PIN, LCD_SDA_PIN);
    if (lcdAddr != 0) {
      Serial.println("SDA/SCL SWAPPED (D21=SCL, D22=SDA)");  // 이대로도 동작은 한다
    } else {
      i2cScan(LCD_SDA_PIN, LCD_SCL_PIN);
    }
  }
  if (lcdAddr == 0) {
    Serial.println("LCD NOT FOUND");
    return;
  }

  delay(50);
  lcdWriteNibble(0x30); delay(5);
  lcdWriteNibble(0x30); delayMicroseconds(150);
  lcdWriteNibble(0x30);
  lcdWriteNibble(0x20);
  lcdCommand(0x28);            // 4비트, 2줄, 5x8
  lcdCommand(0x0C);            // 표시 켬, 커서 끔
  lcdCommand(0x01); delay(2);  // 화면 지움
  lcdCommand(0x06);            // 커서 오른쪽 이동

  lcdPrintRow(0, "AI         HUMAN");
  lcdShowScore(0, 0);
  Serial.print("LCD 0x");
  Serial.println(lcdAddr, HEX);
}

// ---------------------------------------------------------------- 시리얼 수신
char lineBuf[32];
size_t lineLen = 0;

void handleLine(const char *line) {
  int a, b;
  if (strcmp(line, "SERVO OFF") == 0) {
    dumpPhase = DUMP_IDLE;
    servoOff();
    Serial.println("SERVO OFF");
  } else if (sscanf(line, "SERVO %d", &a) == 1) {
    dumpPhase = DUMP_IDLE;
    a = constrain(a, 0, 180);
    servoWrite(a);
    Serial.print("ANGLE ");
    Serial.println(a);
  } else if (sscanf(line, "DUMP %d %d", &a, &b) == 2) {
    dumpStart(constrain(a, 0, 180), constrain(b, 0, 180));
  } else if (sscanf(line, "SCORE %d %d", &a, &b) == 2) {
    lcdShowScore(a, b);
  } else if (strcmp(line, "LCD") == 0) {
    lcdBegin();
  }
}

void serialUpdate() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      lineBuf[lineLen] = '\0';
      if (lineLen > 0) handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }
  }
}

// ---------------------------------------------------------------- 메인
void setup() {
  Serial.begin(115200);
  servoBegin();
  Serial.println("HWTEST");
  buttonsBegin();
  lcdBegin();
}

void loop() {
  buttonsUpdate();
  serialUpdate();
  dumpUpdate();
}
