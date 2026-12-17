// Robot vs 인간 할리갈리: MCU 펌웨어 (ESP32 Dev Module)
//
// 시리얼 프로토콜 (115200 baud, 줄 단위 ASCII)
//   MCU -> PC : "B1" / "B2"  버튼 눌림 (먼저 누른 쪽만)
//   MCU -> PC : "DONE"       덤프 완료
//   PC -> MCU : "DUMP"       덤프 모터 구동
//   PC -> MCU : "SCORE a b"  LCD 점수 표시 갱신 (a = AI, b = 인간). 화면에는 "인간 : AI" 순으로 표시
//   PC -> MCU : "LCD REFRESH" LCD만 다시 초기화하고 마지막 점수 표시 (응답: "LCD READY")
//   PC -> MCU : "SERVO HOME" 펌웨어에 설정된 닫힘 각도로 이동 (응답: "ANGLE HOME")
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
const int LCD_COLS = 16;               // 16x2 문자 LCD
const bool LCD_UPSIDE_DOWN = true;     // LCD를 거꾸로 달았을 때 true (글자를 180도 돌려 표시)
// 화면 배치: 왼쪽 = 인간, 오른쪽 = AI
const char LCD_LABEL_LEFT[] = "HUMAN";
const char LCD_LABEL_RIGHT[] = "AI";

const int ANGLE_INIT = 91;          // 닫힘(대기) 각도
const int ANGLE_OPEN = 5;            // 열림 각도
const unsigned long OPEN_HOLD_MS = 2000;     // 열린 채 유지하는 시간
const unsigned long SERVO_TRAVEL_MS = 500;   // 닫힘 각도로 돌아가는 데 주는 시간 (이후 DONE)

// 한쪽이 눌린 뒤 이 시간 동안은 두 버튼 모두 무시한다 (선착 판정).
const unsigned long LOCKOUT_MS = 300;
// 누름과 해제 모두 이 시간 동안 입력이 유지되어야 인정한다.
const unsigned long BUTTON_STABLE_MS = 30;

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
// 인터럽트는 하강 에지의 순서를 기록하고, 루프가 실제로 유지된 입력인지 확인한다.
volatile uint32_t edgeNumber = 0;
volatile uint32_t latestEdge[2] = {0, 0};

struct ButtonState {
  bool rawPressed;
  bool pressed;
  unsigned long rawSince;
  uint32_t lastEdge;
};

ButtonState buttons[2];
bool locked = false;

unsigned long lockStart = 0;

void IRAM_ATTR onPress(int index) {
  edgeNumber = edgeNumber + 1;
  latestEdge[index] = edgeNumber;
}

void IRAM_ATTR onPress1() { onPress(0); }
void IRAM_ATTR onPress2() { onPress(1); }

void buttonsBegin() {
  for (int i = 0; i < 2; i++) {
    pinMode(BUTTON_PINS[i], INPUT_PULLUP);
    bool pressed = digitalRead(BUTTON_PINS[i]) == LOW;
    buttons[i] = {pressed, pressed, millis(), 0};
  }
  attachInterrupt(digitalPinToInterrupt(BUTTON_PINS[0]), onPress1, FALLING);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PINS[1]), onPress2, FALLING);
}

void buttonsUpdate() {
  const unsigned long now = millis();
  if (locked && now - lockStart >= LOCKOUT_MS) locked = false;

  noInterrupts();
  const uint32_t edges[2] = {latestEdge[0], latestEdge[1]};
  interrupts();

  int winner = -1;
  for (int i = 0; i < 2; i++) {
    ButtonState &button = buttons[i];
    const bool rawPressed = digitalRead(BUTTON_PINS[i]) == LOW;
    if (rawPressed != button.rawPressed || edges[i] != button.lastEdge) {
      button.rawPressed = rawPressed;
      button.rawSince = now;
      button.lastEdge = edges[i];
    }
    if (rawPressed == button.pressed || now - button.rawSince < BUTTON_STABLE_MS) continue;
    button.pressed = rawPressed;
    if (!rawPressed) continue;
    if (winner < 0 || static_cast<int32_t>(button.lastEdge - buttons[winner].lastEdge) < 0) {
      winner = i;
    }
  }

  if (!locked && winner >= 0) {
    locked = true;
    lockStart = now;
    Serial.print('B');
    Serial.println(winner + 1);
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
bool lcdWriteFailed = false;

bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void lcdExpanderWrite(uint8_t data) {
  Wire.beginTransmission(lcdAddr);
  Wire.write(data | LCD_BACKLIGHT);
  if (Wire.endTransmission() != 0) lcdWriteFailed = true;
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

// ---- 180도 뒤집어 표시 (LCD_UPSIDE_DOWN)
// 문자 LCD에는 회전 기능이 없어서, 줄 순서와 글자 순서를 뒤집고 글자 모양도 뒤집어 보낸다.
// 0, 8, H, I, N, :, - 등은 뒤집어도 같은 모양이고 6<->9, M<->W는 서로 바꿔 쓰면 된다.
// 그렇지 않은 글자는 사용자 정의 글자(최대 8개)로 만든다. 여기 없는 글자는 뒤집히지 않고 나온다.
const char LCD_FLIP_CHARS[8] = {'A', 'U', '1', '2', '3', '4', '5', '7'};
const uint8_t LCD_FLIP_GLYPHS[8][7] = {  // 바로 선 모양 (5x7). 보낼 때 뒤집는다.
  {0b01110, 0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001},  // A
  {0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110},  // U
  {0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110},  // 1
  {0b01110, 0b10001, 0b00001, 0b00010, 0b00100, 0b01000, 0b11111},  // 2
  {0b11111, 0b00010, 0b00100, 0b00010, 0b00001, 0b10001, 0b01110},  // 3
  {0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010},  // 4
  {0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110},  // 5
  {0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000},  // 7
};

uint8_t lcdReverse5(uint8_t bits) {
  uint8_t out = 0;
  for (int i = 0; i < 5; i++) {
    if (bits & (1 << i)) out |= 1 << (4 - i);
  }
  return out;
}

void lcdLoadFlippedGlyphs() {
  for (int i = 0; i < 8; i++) {
    lcdCommand(0x40 | (i << 3));  // 사용자 정의 글자 i번
    for (int r = 0; r < 7; r++) lcdSend(lcdReverse5(LCD_FLIP_GLYPHS[i][6 - r]), LCD_RS);
    lcdSend(0, LCD_RS);           // 커서 줄은 비움
  }
}

uint8_t lcdFlipChar(char c) {
  for (int i = 0; i < 8; i++) {
    if (c == LCD_FLIP_CHARS[i]) return 8 + i;  // 코드 8~15는 사용자 정의 글자 0~7과 같다
  }
  switch (c) {
    case '6': return '9';
    case '9': return '6';
    case 'M': return 'W';
    case 'W': return 'M';
    default:  return (uint8_t)c;
  }
}

// row: 보는 사람 기준 줄 번호 (0 = 윗줄, 1 = 아랫줄)
void lcdPrintRow(int row, const char *text) {
  static const uint8_t ROW_OFFSETS[2] = {0x00, 0x40};
  if (!LCD_UPSIDE_DOWN) {
    lcdCommand(0x80 | ROW_OFFSETS[row]);
    for (const char *p = text; *p != '\0'; p++) lcdSend((uint8_t)*p, LCD_RS);
    return;
  }
  // 뒤집힌 화면: 반대쪽 줄에, 줄의 오른쪽 끝에 맞춰, 뒤에서부터 쓴다.
  int len = strlen(text);
  if (len > LCD_COLS) len = LCD_COLS;
  lcdCommand(0x80 | (ROW_OFFSETS[1 - row] + (LCD_COLS - len)));
  for (int i = len - 1; i >= 0; i--) lcdSend(lcdFlipChar(text[i]), LCD_RS);
}

int lcdAi = 0;      // 마지막으로 받은 점수
int lcdHuman = 0;

void lcdDrawScore() {
  // "0 : 0"을 가운데에 둔다: 왼쪽 점수는 오른쪽 정렬, 오른쪽 점수는 왼쪽 정렬.
  char row[LCD_COLS + 1];
  int half = (LCD_COLS - 3) / 2;
  snprintf(row, sizeof(row), "%*d : %-*d", half, lcdHuman, LCD_COLS - 3 - half, lcdAi);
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
  lcdWriteFailed = false;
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
  if (LCD_UPSIDE_DOWN) lcdLoadFlippedGlyphs();

  char row[LCD_COLS + 1];
  snprintf(row, sizeof(row), "%-*s%s",
           (int)(LCD_COLS - strlen(LCD_LABEL_RIGHT)), LCD_LABEL_LEFT, LCD_LABEL_RIGHT);
  lcdPrintRow(0, row);
  lcdDrawScore();
  if (lcdWriteFailed) {
    lcdAddr = 0;
    if (report) Serial.println("LCD WRITE FAILED");
    return false;
  }
  if (report) {
    Serial.print("LCD 0x");
    Serial.println(lcdAddr, HEX);
  }
  return true;
}

void lcdShowScore(int ai, int human) {
  lcdAi = ai;
  lcdHuman = human;
  if (lcdAddr != 0 && !lcdWriteFailed) {
    lcdDrawScore();
    if (!lcdWriteFailed) return;
  }
  lcdBegin(false);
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
      else if (strcmp(lineBuf, "LCD REFRESH") == 0) {
        if (dumpPhase == DUMP_IDLE) Serial.println(lcdBegin(true) ? "LCD READY" : "LCD ERROR");
        else Serial.println("LCD BUSY");
      }
      else if (strcmp(lineBuf, "SERVO HOME") == 0) {
        if (dumpPhase == DUMP_IDLE) {
          servoWrite(ANGLE_INIT);
          Serial.println("ANGLE HOME");
        } else {
          Serial.println("BUSY");
        }
      }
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
  buttonsBegin();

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
