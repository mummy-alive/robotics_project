#include <Arduino.h>

namespace {

// 빨간 버튼 신호는 실물 테스트에서 GPIO26으로 들어왔습니다.
constexpr uint8_t kButtonPin = 26;
constexpr uint8_t kOtherInputPin = 25;
constexpr uint32_t kDebounceMs = 30;
constexpr unsigned long kBaudRate = 115200;

static_assert(kOtherInputPin != kButtonPin, "Use a separate GPIO for each input");

class DebouncedInput {
 public:
  DebouncedInput(uint8_t pin, uint8_t mode, int activeLevel, const char* name,
                 const char* activeText, const char* inactiveText)
      : pin_(pin), mode_(mode), activeLevel_(activeLevel), name_(name),
        activeText_(activeText), inactiveText_(inactiveText) {}

  void begin() {
    pinMode(pin_, mode_);
    pendingLevel_ = digitalRead(pin_);
    pendingSince_ = millis();
    stableLevel_ = -1;
  }

  void poll(uint32_t now) {
    const int level = digitalRead(pin_);
    if (level != pendingLevel_) {
      pendingLevel_ = level;
      pendingSince_ = now;
      return;
    }

    if (level == stableLevel_ || now - pendingSince_ < kDebounceMs) {
      return;
    }

    const bool firstReading = stableLevel_ == -1;
    stableLevel_ = level;
    const bool active = level == activeLevel_;
    Serial.print(firstReading ? "STATE " : "EVENT ");
    Serial.print(name_);
    Serial.print(' ');
    Serial.println(active ? activeText_ : inactiveText_);
    if (!firstReading && pin_ == kButtonPin && active) {
      Serial.println(1);
    }
  }

 private:
  const uint8_t pin_;
  const uint8_t mode_;
  const int activeLevel_;
  const char* const name_;
  const char* const activeText_;
  const char* const inactiveText_;
  int pendingLevel_ = HIGH;
  int stableLevel_ = -1;
  uint32_t pendingSince_ = 0;
};

// 기존 GPIO별 시리얼 이벤트와 함께 빨간 버튼 눌림에 숫자 1을 출력합니다.
DebouncedInput pushButton(kButtonPin, INPUT_PULLUP, LOW, "SWITCH", "ON", "OFF");
DebouncedInput otherInput(kOtherInputPin, INPUT_PULLUP, LOW, "BUTTON", "PRESSED", "RELEASED");

}  // namespace

void setup() {
  Serial.begin(kBaudRate);
  pushButton.begin();
  otherInput.begin();
}

void loop() {
  const uint32_t now = millis();
  pushButton.poll(now);
  otherInput.poll(now);
}
