// Robot vs 인간 할리갈리: MCU 펌웨어 (ESP32 Dev Module)
//
// 시리얼 프로토콜 (115200 baud, 줄 단위 ASCII)
//   MCU -> PC : "B1" / "B2"  버튼 눌림 (먼저 누른 쪽만)
//   MCU -> PC : "DONE"       덤프 완료
//   PC -> MCU : "DUMP"       덤프 모터 구동
//   PC -> MCU : "SCORE a b"  LCD 점수 표시 갱신 (a = AI(왼쪽), b = 인간(오른쪽))
//   PC -> MCU : "SERVO n"    서보를 n도로 이동 (각도 조정용 테스트 명령)
//
// 배선 [가정]
//   버튼: 핀 - 버튼 - GND (내부 풀업 사용, 누르면 LOW)
//   서보: 신호선만 D32. 전원은 외부 5V, GND는 ESP32와 공통.
//   LCD : I2C 문자 LCD (PCF8574 백팩). SDA = D21, SCL = D22, VCC = VIN(5V).
//         3V3에 연결하면 명암이 부족해 글자가 보이지 않는다.

#include <Arduino.h>
#include <Wire.h>

// ---------------------------------------------------------------- 설정
const int BUTTON_PINS[2] = {14, 26};   // 부저 1 (AI), 부저 2 (인간)
const int SERVO_PIN = 32;

const int LCD_SDA_PIN = 21;
const int LCD_SCL_PIN = 22;
const int LCD_COLS = 16;               // 2004 LCD면 20
const char LCD_LABEL_LEFT[] = "AI";
const char LCD_LABEL_RIGHT[] = "HUMAN";

const int ANGLE_INIT = 82;          // 닫힘(대기) 각도
const int ANGLE_OPEN = 5;            // 열림 각도
const unsigned long OPEN_HOLD_MS = 2000;     // 열린 채 유지하는 시간
const unsigned long SERVO_TRAVEL_MS = 500;   // 닫힘 각도로 돌아가는 데 주는 시간 (이후 DONE)

// 한쪽이 눌린 뒤 이 시간 동안은 두 버튼 모두 무시한다 (선착 판정).
const unsigned long LOCKOUT_MS = 300;
// 버튼이 이 시간 동안 계속 떼어져 있어야 다시 누름으로 인정한다 (채터링 방지).
const unsigned long RELEASE_STABLE_MS = 30;

// 서보 펄스 폭 [가정]: 0도 = 500us, 180도 = 2400us. 서보에 맞게 조정.
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2400;
const int SERVO_FREQ = 50;
const int SERVO_RES_BITS = 16;
const int SERVO_CHANNEL = 0;           // arduino-esp32 core 2.x에서만 사용

// ---------------------------------------------------------------- 서보
void servoWrite(int angle) {
  long us = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  uint32_t duty = (uint32_t)((us * ((1L << SERVO_RES_BITS) - 1)) / (1000000L / SERVO_FREQ));
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(SERVO_CHANNEL, duty);
#endif
}

void servoBegin() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SERVO_PIN, SERVO_FREQ, SERVO_RES_BITS);
#else
  ledcSetup(SERVO_CHANNEL, SERVO_FREQ, SERVO_RES_BITS);
  ledcAttachPin(SERVO_PIN, SERVO_CHANNEL);
#endif
  servoWrite(ANGLE_INIT);
}

// ---------------------------------------------------------------- 버튼
// 선착 판정은 인터럽트에서 한다: 잠겨 있지 않을 때 먼저 들어온 하강 에지가 이긴다.
volatile int8_t pendingPlayer = 0;        // 보낼 플레이어 (0이면 없음)
volatile bool locked = false;             // 선착 확정 후 잠금
volatile bool ready[2] = {true, true};    // 버튼이 떼어진 것이 확인된 상태인가

unsigned long lockStart = 0;
unsigned long highSince[2] = {0, 0};

void IRAM_ATTR onPress(int index) {
  if (!ready[index]) return;   // 채터링 또는 아직 안 뗀 버튼
  ready[index] = false;        // 떼어진 것이 확인될 때까지 다시 인정하지 않는다
  if (locked) return;          // 간발의 차로 늦은 쪽
  locked = true;
  pendingPlayer = index + 1;
}

void IRAM_ATTR onPress1() { onPress(0); }
void IRAM_ATTR onPress2() { onPress(1); }

void buttonsUpdate() {
  unsigned long now = millis();

  noInterrupts();
  int8_t player = pendingPlayer;
  pendingPlayer = 0;
  interrupts();
  if (player != 0) {
    Serial.print('B');
    Serial.println(player);
    lockStart = now;
  } else if (locked && now - lockStart >= LOCKOUT_MS) {
    locked = false;
  }

  for (int i = 0; i < 2; i++) {
    if (ready[i]) continue;
    if (digitalRead(BUTTON_PINS[i]) == LOW) {
      highSince[i] = 0;
    } else if (highSince[i] == 0) {
      highSince[i] = now | 1;  // 0은 "아직 안 떼어짐" 표시로 쓴다
    } else if (now - highSince[i] >= RELEASE_STABLE_MS) {
      highSince[i] = 0;
      ready[i] = true;
    }
  }
}

// ---------------------------------------------------------------- 덤프
enum DumpPhase { DUMP_IDLE, DUMP_OPEN, DUMP_CLOSING };
DumpPhase dumpPhase = DUMP_IDLE;
unsigned long dumpPhaseStart = 0;

void dumpStart() {
  if (dumpPhase != DUMP_IDLE) return;  // 이미 덤프 중
  servoWrite(ANGLE_OPEN);
  dumpPhase = DUMP_OPEN;
  dumpPhaseStart = millis();
}

void dumpUpdate() {
  unsigned long now = millis();
  if (dumpPhase == DUMP_OPEN && now - dumpPhaseStart >= OPEN_HOLD_MS) {
    servoWrite(ANGLE_INIT);
    dumpPhase = DUMP_CLOSING;
    dumpPhaseStart = now;
  } else if (dumpPhase == DUMP_CLOSING && now - dumpPhaseStart >= SERVO_TRAVEL_MS) {
    dumpPhase = DUMP_IDLE;
    Serial.println("DONE");
    lcdBegin(false);  // 서보가 움직이는 동안 LCD가 초기화를 잃었을 수 있어 다시 그린다
  }
}

// ---------------------------------------------------------------- LCD
// HD44780 + PCF8574 백팩 (4비트 모드). 백팩 핀 배치: P0=RS, P1=RW, P2=EN, P3=백라이트, P4~P7=D4~D7.
const uint8_t LCD_RS = 0x01;
const uint8_t LCD_EN = 0x04;
const uint8_t LCD_BACKLIGHT = 0x08;

uint8_t lcdAddr = 0;  // 0이면 LCD를 찾지 못함

bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void lcdExpanderWrite(uint8_t data) {
  Wire.beginTransmission(lcdAddr);
  Wire.write(data | LCD_BACKLIGHT);
  Wire.endTransmission();
}

void lcdWriteNibble(uint8_t data) {  // 상위 4비트 = 데이터, 하위 = RS
  // RS와 데이터를 먼저 내보내 안정시킨 뒤 EN을 올렸다 내린다.
  // (EN과 동시에 바꾸면 RS 셋업 시간이 부족해 글자가 명령으로 잘못 읽힌다.)
  lcdExpanderWrite(data);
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
  static const uint8_t ROW_OFFSETS[4] = {0x00, 0x40, 0x14, 0x54};
  lcdCommand(0x80 | ROW_OFFSETS[row]);
  for (const char *p = text; *p != '\0'; p++) lcdSend((uint8_t)*p, LCD_RS);
}

int lcdLeft = 0;   // 마지막으로 표시한 점수
int lcdRight = 0;

void lcdDrawScore() {
  // "0 : 0"을 가운데에 둔다: 왼쪽 점수는 오른쪽 정렬, 오른쪽 점수는 왼쪽 정렬.
  char row[LCD_COLS + 1];
  int half = (LCD_COLS - 3) / 2;
  snprintf(row, sizeof(row), "%*d : %-*d", half, lcdLeft, LCD_COLS - 3 - half, lcdRight);
  lcdPrintRow(1, row);
}

// 주어진 핀으로 I2C를 열고 LCD 백팩 주소를 찾는다. 없으면 0.
uint8_t lcdFind(int sdaPin, int sclPin) {
  Wire.end();
  Wire.begin(sdaPin, sclPin);
  // 백팩 주소는 보통 0x27 또는 0x3F. 못 찾으면 가능한 범위를 훑는다.
  const uint8_t candidates[] = {0x27, 0x3F};
  for (uint8_t addr : candidates) {
    if (i2cPresent(addr)) return addr;
  }
  for (uint8_t addr = 0x20; addr <= 0x3F; addr++) {
    if ((addr <= 0x27 || addr >= 0x38) && i2cPresent(addr)) return addr;
  }
  return 0;
}

// LCD를 찾아 초기화하고 라벨과 마지막 점수를 그린다. 성공하면 true.
// 서보가 움직일 때 전원 전압이 흔들리면 LCD가 응답을 못 하거나 초기화를 잃을 수 있어서,
// 부팅 때뿐 아니라 덤프가 끝난 뒤와 LCD를 못 찾은 상태에서 점수가 올 때도 다시 부른다.
bool lcdBegin(bool report) {
  lcdAddr = lcdFind(LCD_SDA_PIN, LCD_SCL_PIN);
  if (lcdAddr == 0) {
    // SDA/SCL이 바뀌어 꽂힌 경우에도 동작하게 반대로도 찾아본다.
    lcdAddr = lcdFind(LCD_SCL_PIN, LCD_SDA_PIN);
    if (lcdAddr != 0 && report) Serial.println("LCD SDA/SCL SWAPPED");
  }
  if (lcdAddr == 0) {
    if (report) Serial.println("LCD NOT FOUND");
    return false;
  }
  if (report) {
    Serial.print("LCD 0x");
    Serial.println(lcdAddr, HEX);
  }

  // HD44780 4비트 모드 초기화 순서
  delay(50);
  lcdWriteNibble(0x30); delay(5);
  lcdWriteNibble(0x30); delayMicroseconds(150);
  lcdWriteNibble(0x30);
  lcdWriteNibble(0x20);
  lcdCommand(0x28);            // 4비트, 2줄, 5x8
  lcdCommand(0x0C);            // 표시 켬, 커서 끔
  lcdCommand(0x01); delay(2);  // 화면 지움
  lcdCommand(0x06);            // 커서 오른쪽 이동

  char row[LCD_COLS + 1];
  snprintf(row, sizeof(row), "%-*s%s",
           (int)(LCD_COLS - strlen(LCD_LABEL_RIGHT)), LCD_LABEL_LEFT, LCD_LABEL_RIGHT);
  lcdPrintRow(0, row);
  lcdDrawScore();
  return true;
}

void lcdShowScore(int left, int right) {
  lcdLeft = left;
  lcdRight = right;
  if (lcdAddr == 0) lcdBegin(false);  // 못 찾은 상태였으면 다시 찾는다 (성공하면 점수까지 그린다)
  else lcdDrawScore();
}

// ---------------------------------------------------------------- 시리얼 수신
char lineBuf[32];
size_t lineLen = 0;

void serialUpdate() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      lineBuf[lineLen] = '\0';
      int left, right;
      if (strcmp(lineBuf, "DUMP") == 0) dumpStart();
      else if (sscanf(lineBuf, "SCORE %d %d", &left, &right) == 2) lcdShowScore(left, right);
      else if (sscanf(lineBuf, "SERVO %d", &left) == 1) {
        // 각도 조정용 테스트 명령. 덤프 동작 중에는 무시한다.
        if (dumpPhase == DUMP_IDLE) {
          left = constrain(left, 0, 180);
          servoWrite(left);
          Serial.print("ANGLE ");
          Serial.println(left);
        } else {
          Serial.println("BUSY");
        }
      }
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
  for (int i = 0; i < 2; i++) pinMode(BUTTON_PINS[i], INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PINS[0]), onPress1, FALLING);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PINS[1]), onPress2, FALLING);

  // 서보가 대기 각도로 가는 동안은 전압이 흔들리므로, 멈춘 뒤에 LCD를 찾는다.
  delay(SERVO_TRAVEL_MS);
  for (int attempt = 0; attempt < 3; attempt++) {
    if (lcdBegin(attempt == 2)) break;  // 마지막 시도에서만 결과를 알린다
    delay(300);
  }
  if (lcdAddr != 0) {
    Serial.print("LCD READY 0x");
    Serial.println(lcdAddr, HEX);
  }
}

void loop() {
  buttonsUpdate();
  serialUpdate();
  dumpUpdate();
}
