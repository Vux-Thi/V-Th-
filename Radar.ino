/*
  ============================================================
  HỆ THỐNG RADAR PHÁT HIỆN VẬT THỂ - ARDUINO NANO ATmega328P
  Servo quét + HC-SR04 + OLED SSD1306 + State Machine
  Không dùng delay() trong vòng lặp chính
  (pulseIn chỉ chặn tối đa khoảng 8ms mỗi lần đo)
  ============================================================
*/

#include <Servo.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------------- CẤU HÌNH CHÂN ----------------
#define TRIG_PIN        2
#define ECHO_PIN        4
#define SERVO1_PIN      5   // MG90S quét radar
#define SERVO2_PIN      6   // MG90S cơ cấu phụ
#define SERVO360_PIN    7   // Servo quay liên tục
#define LED_GREEN_PIN   8
#define LED_RED_PIN     12
#define BUZZER_PIN      3

// ---------------- CẤU HÌNH OLED ----------------
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ---------------- CẤU HÌNH SERVO ----------------
Servo servo1;   // quét radar
Servo servo2;   // cơ cấu phụ
Servo servo360; // quay liên tục

// Giới hạn cơ khí servo 180°
const int SERVO1_MIN = 0;
const int SERVO1_MAX = 180;
const int SERVO1_CENTER = 90;

// Servo 360°: giá trị dừng (xung trung tính) - CẦN HIỆU CHỈNH THỰC TẾ
const int SERVO360_STOP_US = 1500;   // 1500µs thường là điểm dừng
const int SERVO360_RUN_US  = 2000;   // >1500: quay một chiều; <1500: chiều ngược lại

// Servo #2: góc ban đầu và góc kích hoạt
const int SERVO2_HOME = 0;
const int SERVO2_TRIGGER = 30;

// ---------------- CẤU HÌNH RADAR ----------------
const int MAX_DISTANCE_CM = 100;      // Ngưỡng phát hiện tối đa (cm)
const int MIN_VALID_CM = 2;           // Khoảng cách tối thiểu hợp lệ
const int MAX_RADIUS_PX = 46;         // Bán kính vẽ radar trên OLED

// Tốc độ quét: thời gian giữa các bước góc (ms)
const unsigned long SCAN_STEP_INTERVAL = 30; // càng nhỏ quét càng nhanh

// Xác nhận mục tiêu / mất mục tiêu
const int DETECT_CONFIRM_COUNT = 3;   // Số lần phát hiện liên tiếp để khóa
const int LOST_CONFIRM_COUNT   = 5;   // Số lần đo thất bại liên tiếp để reset

// Lọc nhiễu HC-SR04
const int MEDIAN_SAMPLES = 3;         // Số mẫu cho median filter
const unsigned long ECHO_TIMEOUT_US = 8000; // ~130cm, đủ cho ngưỡng 100cm
const int NO_TARGET_CM = 999;         // Giá trị thay cho mẫu không có tiếng vọng

// Buzzer: nhịp báo động
const unsigned long BUZZER_FAST_MS = 120;
const unsigned long BUZZER_SLOW_MS = 450;

// ---------------- BIẾN TOÀN CỤC ----------------
enum State {
  STATE_SCAN,
  STATE_DETECT,
  STATE_LOCK,
  STATE_RESET
};
State currentState = STATE_SCAN;

// Quét servo
int scanAngle = SERVO1_CENTER;
int scanDir = 1;                      // +1: tăng góc, -1: giảm góc
unsigned long lastScanMove = 0;

// Đo khoảng cách
unsigned long lastMeasureTime = 0;
const unsigned long MEASURE_INTERVAL = 40; // ms giữa 2 xung phát (tránh vọng cũ)
int samples[MEDIAN_SAMPLES];
int sampleCount = 0;
int lastValidDistance = -1;

// Xác nhận mục tiêu / mất mục tiêu
int detectCount = 0;
int lostCount = 0;

// Mục tiêu bị khóa
int targetAngle = 0;
int targetDistance = 0;

// Servo #2 và Servo 360°
bool servo2Activated = false;
bool servo360Running = false;
unsigned long servo2StartTime = 0;
const unsigned long SERVO3_DELAY = 400; // ms, chờ servo 2 quay xong

// Buzzer
unsigned long lastBuzzerToggle = 0;
bool buzzerState = false;
int buzzerPhase = 0; // 0: nhanh, 1: chậm

// Thời gian
unsigned long lastDisplayUpdate = 0;
const unsigned long DISPLAY_INTERVAL = 50; // ms

// ============================================================
// KHAI BÁO HÀM
// ============================================================

int measureDistanceOnce();
bool updateMeasurement(int &d);
void polarToPixel(int angle, int distanceCm, int &px, int &py);
void drawRadarBackground();
void drawSweepLine(int angle);
void renderDisplay();
void setLeds(bool greenOn, bool redOn);
void startBuzzerAlarm();
void stopBuzzerAlarm();
void updateBuzzer();
void moveServo1To(int angle);
void activateServo2();
void deactivateServo2();
void startServo360();
void stopServo360();
void enterState(State newState);
void updateScanState();
void updateDetectState();
void updateLockState();
void updateResetState();

// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(9600);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(LED_GREEN_PIN, LOW);
  digitalWrite(LED_RED_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  // Khởi tạo servo
  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);
  servo360.attach(SERVO360_PIN);

  servo1.write(SERVO1_CENTER);
  servo2.write(SERVO2_HOME);
  servo360.writeMicroseconds(SERVO360_STOP_US);

  delay(500); // Chờ servo ổn định lúc khởi động (chấp nhận được trong setup)

  // Khởi tạo OLED
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 allocation failed"));
    for (;;); // Dừng nếu không khởi tạo được OLED
  }
  display.clearDisplay();
  display.display();

  // Trạng thái ban đầu
  enterState(STATE_SCAN);
  lastScanMove = millis();
  lastMeasureTime = millis();
}

// ============================================================
// LOOP CHÍNH
// ============================================================

void loop() {
  unsigned long now = millis();

  // Cập nhật state machine
  switch (currentState) {
    case STATE_SCAN:
      updateScanState();
      break;
    case STATE_DETECT:
      updateDetectState();
      break;
    case STATE_LOCK:
      updateLockState();
      break;
    case STATE_RESET:
      updateResetState();
      break;
  }

  // Cập nhật OLED định kỳ (không chặn)
  if (now - lastDisplayUpdate >= DISPLAY_INTERVAL) {
    lastDisplayUpdate = now;
    renderDisplay();
  }
}

// ============================================================
// HÀM TIỆN ÍCH
// ============================================================

int measureDistanceOnce() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) return -1;

  int cm = (int)(duration * 0.034 / 2.0);
  if (cm < MIN_VALID_CM || cm > 400) return -1; // ngoài tầm hợp lệ
  return cm;
}

// Median filter không chặn: mỗi MEASURE_INTERVAL chỉ lấy 1 mẫu.
// Trả về true khi đã đủ mẫu; d = trung vị, hoặc -1 nếu không có vật.
bool updateMeasurement(int &d) {
  unsigned long now = millis();
  if (now - lastMeasureTime < MEASURE_INTERVAL) return false;
  lastMeasureTime = now;

  int s = measureDistanceOnce();
  samples[sampleCount++] = (s == -1) ? NO_TARGET_CM : s;
  if (sampleCount < MEDIAN_SAMPLES) return false;
  sampleCount = 0;

  // Sắp xếp tăng dần
  for (int i = 0; i < MEDIAN_SAMPLES - 1; i++) {
    for (int j = i + 1; j < MEDIAN_SAMPLES; j++) {
      if (samples[j] < samples[i]) {
        int tmp = samples[i];
        samples[i] = samples[j];
        samples[j] = tmp;
      }
    }
  }
  d = samples[MEDIAN_SAMPLES / 2];
  if (d == NO_TARGET_CM) d = -1;
  return true;
}

// Chuyển đổi góc + khoảng cách thành tọa độ pixel trên OLED (nửa trên)
void polarToPixel(int angle, int distanceCm, int &px, int &py) {
  // Tâm radar: giữa cạnh dưới màn hình
  int cx = SCREEN_WIDTH / 2;
  int cy = SCREEN_HEIGHT - 1;

  float radius = (float)distanceCm / (float)MAX_DISTANCE_CM * MAX_RADIUS_PX;
  if (radius > MAX_RADIUS_PX) radius = MAX_RADIUS_PX;

  float rad = angle * PI / 180.0;
  px = cx + (int)(radius * cos(rad));
  py = cy - (int)(radius * sin(rad)); // y lật ngược vì OLED gốc trên-trái
}

// ============================================================
// HIỂN THỊ OLED
// ============================================================

void drawRadarBackground() {
  int cx = SCREEN_WIDTH / 2;
  int cy = SCREEN_HEIGHT - 1;

  // Vòng tròn đồng tâm
  display.drawCircle(cx, cy, MAX_RADIUS_PX, SSD1306_WHITE);
  display.drawCircle(cx, cy, MAX_RADIUS_PX * 2 / 3, SSD1306_WHITE);
  display.drawCircle(cx, cy, MAX_RADIUS_PX / 3, SSD1306_WHITE);

  // Vạch chia góc 0°–180° (mỗi 30°)
  for (int a = 0; a <= 180; a += 30) {
    float rad = a * PI / 180.0;
    int x1 = cx + (int)((MAX_RADIUS_PX - 3) * cos(rad));
    int y1 = cy - (int)((MAX_RADIUS_PX - 3) * sin(rad));
    int x2 = cx + (int)(MAX_RADIUS_PX * cos(rad));
    int y2 = cy - (int)(MAX_RADIUS_PX * sin(rad));
    display.drawLine(x1, y1, x2, y2, SSD1306_WHITE);
  }
}

void drawSweepLine(int angle) {
  int cx = SCREEN_WIDTH / 2;
  int cy = SCREEN_HEIGHT - 1;
  float rad = angle * PI / 180.0;
  int x = cx + (int)(MAX_RADIUS_PX * cos(rad));
  int y = cy - (int)(MAX_RADIUS_PX * sin(rad));
  display.drawLine(cx, cy, x, y, SSD1306_WHITE);
}

void renderDisplay() {
  display.clearDisplay();

  // Vẽ nền radar
  drawRadarBackground();

  if (currentState == STATE_LOCK || currentState == STATE_DETECT) {
    // Vẽ đường quét tại góc khóa
    drawSweepLine(targetAngle);

    // Vẽ chấm đỏ mục tiêu
    int px, py;
    polarToPixel(targetAngle, targetDistance, px, py);

    // Chấm đỏ: vẽ hình tròn đặc bằng nhiều pixel
    display.fillCircle(px, py, 2, SSD1306_WHITE);
    display.drawCircle(px, py, 4, SSD1306_WHITE);

    // Thông tin trạng thái
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    if (currentState == STATE_LOCK) {
      display.print(F("TARGET LOCKED"));
    } else {
      display.print(F("TARGET DETECTED"));
    }

    display.setCursor(0, 8);
    display.print(F("ANG:"));
    display.print(targetAngle);
    display.write(247); // ký hiệu độ trong font mặc định

    display.setCursor(64, 8);
    display.print(F("DIST:"));
    display.print(targetDistance);
    display.print(F("cm"));
  } else {
    // STATE_SCAN hoặc STATE_RESET
    drawSweepLine(scanAngle);

    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.print(F("RADAR SCANNING"));

    display.setCursor(0, 8);
    display.print(F("ANG:"));
    display.print(scanAngle);
    display.write(247); // ký hiệu độ trong font mặc định

    if (lastValidDistance != -1) {
      display.setCursor(64, 8);
      display.print(F("DIST:"));
      display.print(lastValidDistance);
      display.print(F("cm"));
    }
  }

  display.display();
}

// ============================================================
// ĐIỀU KHIỂN NGOẠI VI
// ============================================================

void setLeds(bool greenOn, bool redOn) {
  digitalWrite(LED_GREEN_PIN, greenOn ? HIGH : LOW);
  digitalWrite(LED_RED_PIN, redOn ? HIGH : LOW);
}

void startBuzzerAlarm() {
  buzzerState = true;
  buzzerPhase = 0;
  lastBuzzerToggle = millis();
  digitalWrite(BUZZER_PIN, HIGH);
}

void stopBuzzerAlarm() {
  buzzerState = false;
  digitalWrite(BUZZER_PIN, LOW);
}

void updateBuzzer() {
  if (!buzzerState) return;

  unsigned long now = millis();
  unsigned long interval = (buzzerPhase == 0) ? BUZZER_FAST_MS : BUZZER_SLOW_MS;

  if (now - lastBuzzerToggle >= interval) {
    lastBuzzerToggle = now;
    digitalWrite(BUZZER_PIN, !digitalRead(BUZZER_PIN));
    buzzerPhase = 1 - buzzerPhase; // luân phiên nhanh/chậm
  }
}

void moveServo1To(int angle) {
  if (angle < SERVO1_MIN) angle = SERVO1_MIN;
  if (angle > SERVO1_MAX) angle = SERVO1_MAX;
  servo1.write(angle);
}

void activateServo2() {
  if (!servo2Activated) {
    servo2.write(SERVO2_TRIGGER);
    servo2Activated = true;
    servo2StartTime = millis();
  }
}

void deactivateServo2() {
  servo2.write(SERVO2_HOME);
  servo2Activated = false;
}

void startServo360() {
  if (!servo360Running) {
    servo360.writeMicroseconds(SERVO360_RUN_US);
    servo360Running = true;
  }
}

void stopServo360() {
  if (servo360Running) {
    servo360.writeMicroseconds(SERVO360_STOP_US);
    servo360Running = false;
  }
}

// ============================================================
// STATE MACHINE
// ============================================================

void enterState(State newState) {
  currentState = newState;

  switch (currentState) {
    case STATE_SCAN:
      setLeds(true, false);
      stopBuzzerAlarm();
      stopServo360();
      deactivateServo2();
      detectCount = 0;
      lostCount = 0;
      lastValidDistance = -1;
      sampleCount = 0;
      break;

    case STATE_DETECT:
      // Servo #1 tạm dừng ở góc hiện tại
      break;

    case STATE_LOCK:
      setLeds(false, true);
      startBuzzerAlarm();
      activateServo2();   // servo 3 chạy sau, trong updateLockState()
      break;

    case STATE_RESET:
      stopServo360();
      deactivateServo2();
      setLeds(true, false);
      stopBuzzerAlarm();
      // Đưa servo #1 về giữa trước khi quét tiếp
      scanAngle = SERVO1_CENTER;
      moveServo1To(scanAngle);
      scanDir = 1;
      detectCount = 0;
      lostCount = 0;
      break;
  }
}

void updateScanState() {
  unsigned long now = millis();

  // Di chuyển servo theo từng bước
  if (now - lastScanMove >= SCAN_STEP_INTERVAL) {
    lastScanMove = now;
    scanAngle += scanDir;

    if (scanAngle >= SERVO1_MAX) {
      scanAngle = SERVO1_MAX;
      scanDir = -1;
    } else if (scanAngle <= SERVO1_MIN) {
      scanAngle = SERVO1_MIN;
      scanDir = 1;
    }

    moveServo1To(scanAngle);
  }

  int d;
  if (!updateMeasurement(d)) return;
  lastValidDistance = d;

  if (d != -1 && d <= MAX_DISTANCE_CM) {
    // Lưu mục tiêu ngay để màn hình DETECT hiển thị đúng
    targetAngle = scanAngle;
    targetDistance = d;
    detectCount = 1;
    enterState(STATE_DETECT);
  }
}

void updateDetectState() {
  int d;
  if (!updateMeasurement(d)) return;

  if (d != -1 && d <= MAX_DISTANCE_CM) {
    targetDistance = d;
    detectCount++;
    if (detectCount >= DETECT_CONFIRM_COUNT) {
      enterState(STATE_LOCK);
    }
  } else {
    enterState(STATE_SCAN); // không còn phát hiện -> quét tiếp
  }
}

void updateLockState() {
  updateBuzzer();

  // Khởi động lệch nhau để tránh sụt áp
  if (millis() - servo2StartTime >= SERVO3_DELAY) {
    startServo360();
  }

  int d;
  if (!updateMeasurement(d)) return;

  if (d != -1 && d <= MAX_DISTANCE_CM) {
    lostCount = 0;
    targetDistance = d;
  } else {
    lostCount++;
    if (lostCount >= LOST_CONFIRM_COUNT) {
      enterState(STATE_RESET);
    }
  }
}

void updateResetState() {
  // Chờ một khoảng ngắn để servo #1 ổn định về 90° rồi chuyển sang SCAN
  static unsigned long resetStart = 0;
  if (resetStart == 0) resetStart = millis();

  if (millis() - resetStart >= 300) {
    resetStart = 0;
    enterState(STATE_SCAN);
  }
}
