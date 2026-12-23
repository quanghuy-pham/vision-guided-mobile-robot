#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_arduino_version.h>

// =====================================================
// 1. WIFI + UDP
// =====================================================
const char* WIFI_SSID = "RobotVisionLab";
const char* WIFI_PASS = "change-me-robot";
const int UDP_PORT = 4210;

WiFiUDP udp;

const unsigned long UDP_TIMEOUT_MS = 700;
const unsigned long VISION_CONTROL_MS = 100;
const unsigned long MOTOR_CONTROL_MS = 50;
const unsigned long PRINT_MS = 100;

unsigned long lastPacketTime = 0;
unsigned long lastVisionControlMs = 0;
unsigned long lastMotorControlMs = 0;
unsigned long lastPrintMs = 0;

bool hasReceivedPacket = false;

// =====================================================
// 2. VISION STATE
// =====================================================
enum VisionState {
  VISION_FOUND,
  VISION_HOLD,
  VISION_LOST,
  VISION_UNKNOWN
};

VisionState visionState = VISION_UNKNOWN;

int markerId = 0;
int cx = 0;
int area = 0;
String latestPacket = "";

// =====================================================
// 3. VISION -> TARGET RPM
// =====================================================
const int FRAME_CENTER_X = 320;
const int CX_DEADZONE = 35;
const int AREA_NEAR_STOP = 90000;

// Các giá trị này chỉnh sau khi chạy thực tế.
float BASE_RPM = 25.0f;
float HOLD_RPM = 12.0f;
float SEARCH_RPM = 15.0f;
float K_TURN = 0.06f;

// Giới hạn độ chênh tốc do độ lệch ảnh tạo ra.
float MAX_TURN_RPM = 20.0f;

// Khi area vượt ngưỡng, xe khóa dừng.
// Khi nhận FOUND với area nhỏ hơn ngưỡng, khóa được mở lại.
bool nearStopActive = false;

// =====================================================
// 4. TB6612 MAPPING THEO FILE ENCODER
// =====================================================
const int STBY = 25;

// Motor A = bánh trái thật
const int PWMA = 26;
const int AIN1 = 27;
const int AIN2 = 14;

// Motor B = bánh phải thật
const int PWMB = 32;
const int BIN1 = 33;
const int BIN2 = 4;

// Chiều tiến thật đã chốt trong code encoder.
const bool MOTOR_A_LEFT_FORWARD_REVERSE = true;
const bool MOTOR_B_RIGHT_FORWARD_REVERSE = false;

// =====================================================
// 5. ENCODER MAPPING THEO FILE ENCODER
// =====================================================
// Bánh phải vật lý dùng GPIO21/22.
// Bánh trái vật lý dùng GPIO18/19.
const int ENC_RIGHT_A = 21;
const int ENC_RIGHT_B = 22;
const int ENC_LEFT_A = 18;
const int ENC_LEFT_B = 19;

const float COUNTS_PER_REV_RIGHT = 996.0f;
const float COUNTS_PER_REV_LEFT = 985.0f;

const int ENC_SIGN_RIGHT = 1;
const int ENC_SIGN_LEFT = 1;

// =====================================================
// 6. PWM
// =====================================================
const int PWM_FREQ = 20000;
const int PWM_RES = 8;

#if ESP_ARDUINO_VERSION_MAJOR < 3
const int PWM_CH_A = 0;
const int PWM_CH_B = 1;
#endif

// =====================================================
// 7. PI TỪ FILE ENCODER
// =====================================================
// Right wheel
float Kp_R = 0.0f;
float Ki_R = 10.9192f;
float Kdc_R = 0.27585f;

// Left wheel
float Kp_L = 0.0f;
float Ki_L = 10.5399f;
float Kdc_L = 0.28637f;

const float RPM_FILTER_ALPHA = 0.65f;
const float PWM_PI_LIMIT = 20.0f;
const float TARGET_RPM_LIMIT = 80.0f;
const float TARGET_RAMP_RPM_PER_S = 60.0f;
const float RPM_OK_BAND = 2.0f;

bool useFeedforward = true;

// =====================================================
// 8. ENCODER COUNTS
// =====================================================
volatile long countRight = 0;
volatile long countLeft = 0;

long prevCountRight = 0;
long prevCountLeft = 0;

// =====================================================
// 9. TARGET + RUNTIME
// =====================================================
// cmdTargetRPM_*: target do vision/state tạo ra.
// targetRPM_*: target sau ramp, đưa vào PI.
float cmdTargetRPM_R = 0.0f;
float cmdTargetRPM_L = 0.0f;

float targetRPM_R = 0.0f;
float targetRPM_L = 0.0f;

float rpmRaw_R = 0.0f;
float rpmRaw_L = 0.0f;
float rpmFilt_R = 0.0f;
float rpmFilt_L = 0.0f;

float integral_R = 0.0f;
float integral_L = 0.0f;
float error_R = 0.0f;
float error_L = 0.0f;

int pwm_R = 0;
int pwm_L = 0;

// =====================================================
// 10. HELPERS
// =====================================================
float clampFloat(float value, float minValue, float maxValue) {
  if (value < minValue) return minValue;
  if (value > maxValue) return maxValue;
  return value;
}

const char* visionStateToText(VisionState state) {
  switch (state) {
    case VISION_FOUND: return "FOUND";
    case VISION_HOLD:  return "HOLD";
    case VISION_LOST:  return "LOST";
    default:           return "UNKNOWN";
  }
}

// =====================================================
// 11. ENCODER ISR
// =====================================================
void IRAM_ATTR rightEncoderISR() {
  bool a = digitalRead(ENC_RIGHT_A);
  bool b = digitalRead(ENC_RIGHT_B);

  if (a == b) countRight += ENC_SIGN_RIGHT;
  else countRight -= ENC_SIGN_RIGHT;
}

void IRAM_ATTR leftEncoderISR() {
  bool a = digitalRead(ENC_LEFT_A);
  bool b = digitalRead(ENC_LEFT_B);

  if (a == b) countLeft += ENC_SIGN_LEFT;
  else countLeft -= ENC_SIGN_LEFT;
}

// =====================================================
// 12. PWM
// =====================================================
void setupPWM() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PWMA, PWM_FREQ, PWM_RES);
  ledcAttach(PWMB, PWM_FREQ, PWM_RES);
#else
  ledcSetup(PWM_CH_A, PWM_FREQ, PWM_RES);
  ledcSetup(PWM_CH_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(PWMA, PWM_CH_A);
  ledcAttachPin(PWMB, PWM_CH_B);
#endif
}

void writePwmA(int duty) {
  duty = constrain(duty, 0, 255);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PWMA, duty);
#else
  ledcWrite(PWM_CH_A, duty);
#endif
}

void writePwmB(int duty) {
  duty = constrain(duty, 0, 255);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PWMB, duty);
#else
  ledcWrite(PWM_CH_B, duty);
#endif
}

// =====================================================
// 13. MOTOR LOW LEVEL
// =====================================================
void setMotorA_LeftPhysical(int pwm, bool reverse) {
  pwm = constrain(abs(pwm), 0, 255);

  if (pwm == 0) {
    writePwmA(0);
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    return;
  }

  if (reverse) {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  } else {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  }

  writePwmA(pwm);
}

void setMotorB_RightPhysical(int pwm, bool reverse) {
  pwm = constrain(abs(pwm), 0, 255);

  if (pwm == 0) {
    writePwmB(0);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    return;
  }

  if (reverse) {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  } else {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  }

  writePwmB(pwm);
}

void setLeftWheel(int pwm, bool forward) {
  bool reverse = forward
    ? MOTOR_A_LEFT_FORWARD_REVERSE
    : !MOTOR_A_LEFT_FORWARD_REVERSE;

  setMotorA_LeftPhysical(pwm, reverse);
}

void setRightWheel(int pwm, bool forward) {
  bool reverse = forward
    ? MOTOR_B_RIGHT_FORWARD_REVERSE
    : !MOTOR_B_RIGHT_FORWARD_REVERSE;

  setMotorB_RightPhysical(pwm, reverse);
}

// =====================================================
// 14. TARGET COMMANDS
// =====================================================
void setWheelTargets(float leftRPM, float rightRPM) {
  cmdTargetRPM_L = clampFloat(
    leftRPM,
    -TARGET_RPM_LIMIT,
    TARGET_RPM_LIMIT
  );

  cmdTargetRPM_R = clampFloat(
    rightRPM,
    -TARGET_RPM_LIMIT,
    TARGET_RPM_LIMIT
  );
}

void commandForward(float rpm) {
  rpm = clampFloat(rpm, 0.0f, TARGET_RPM_LIMIT);
  setWheelTargets(rpm, rpm);
}

void commandRotateLeft(float rpm) {
  rpm = clampFloat(rpm, 0.0f, TARGET_RPM_LIMIT);
  setWheelTargets(-rpm, rpm);
}

void commandStop() {
  setWheelTargets(0.0f, 0.0f);
}

// Dùng cho timeout và area quá gần: dừng ngay, bỏ qua ramp.
void emergencyStop() {
  cmdTargetRPM_R = 0.0f;
  cmdTargetRPM_L = 0.0f;

  targetRPM_R = 0.0f;
  targetRPM_L = 0.0f;

  integral_R = 0.0f;
  integral_L = 0.0f;

  error_R = 0.0f;
  error_L = 0.0f;

  pwm_R = 0;
  pwm_L = 0;

  setLeftWheel(0, true);
  setRightWheel(0, true);
  digitalWrite(STBY, LOW);
}

// =====================================================
// 15. ENCODER / RPM
// =====================================================
void resetCounts() {
  noInterrupts();
  countRight = 0;
  countLeft = 0;
  interrupts();

  prevCountRight = 0;
  prevCountLeft = 0;

  rpmRaw_R = 0.0f;
  rpmRaw_L = 0.0f;
  rpmFilt_R = 0.0f;
  rpmFilt_L = 0.0f;
}

void readCounts(long &rightCount, long &leftCount) {
  noInterrupts();
  rightCount = countRight;
  leftCount = countLeft;
  interrupts();
}

void updateRPM(float dt) {
  if (dt <= 0.0f) return;

  long currentRight;
  long currentLeft;
  readCounts(currentRight, currentLeft);

  long deltaRight = currentRight - prevCountRight;
  long deltaLeft = currentLeft - prevCountLeft;

  prevCountRight = currentRight;
  prevCountLeft = currentLeft;

  // Giữ cách đo độ lớn RPM như code encoder cũ.
  rpmRaw_R = fabs(
    ((float)deltaRight / COUNTS_PER_REV_RIGHT) * (60.0f / dt)
  );

  rpmRaw_L = fabs(
    ((float)deltaLeft / COUNTS_PER_REV_LEFT) * (60.0f / dt)
  );

  rpmFilt_R =
    RPM_FILTER_ALPHA * rpmFilt_R +
    (1.0f - RPM_FILTER_ALPHA) * rpmRaw_R;

  rpmFilt_L =
    RPM_FILTER_ALPHA * rpmFilt_L +
    (1.0f - RPM_FILTER_ALPHA) * rpmRaw_L;
}

// =====================================================
// 16. TARGET RAMP
// =====================================================
float rampToward(float current, float target, float maxStep) {
  if (current < target) {
    current += maxStep;
    if (current > target) current = target;
  } else if (current > target) {
    current -= maxStep;
    if (current < target) current = target;
  }

  return current;
}

void updateTargetRamp(float dt) {
  float maxStep = TARGET_RAMP_RPM_PER_S * dt;

  targetRPM_R = rampToward(
    targetRPM_R,
    cmdTargetRPM_R,
    maxStep
  );

  targetRPM_L = rampToward(
    targetRPM_L,
    cmdTargetRPM_L,
    maxStep
  );
}

// =====================================================
// 17. PI CONTROL
// =====================================================
int computePI(
  float targetRPM,
  float measuredRPM,
  float &integral,
  float &error,
  float Kp,
  float Ki,
  float Kdc,
  float dt
) {
  float targetAbs = fabs(targetRPM);

  if (targetAbs < 0.1f) {
    integral = 0.0f;
    error = 0.0f;
    return 0;
  }

  error = targetAbs - measuredRPM;

  float pwmFF = 0.0f;
  if (useFeedforward && Kdc > 0.001f) {
    pwmFF = targetAbs / Kdc;
  }

  integral += error * dt;

  float iLimit = PWM_PI_LIMIT / max(Ki, 0.001f);
  integral = clampFloat(integral, -iLimit, iLimit);

  float pwmPI = Kp * error + Ki * integral;
  pwmPI = clampFloat(pwmPI, -PWM_PI_LIMIT, PWM_PI_LIMIT);

  float pwmFloat = pwmFF + pwmPI;
  return constrain((int)(pwmFloat + 0.5f), 0, 255);
}

void updateMotorControl(float dt) {
  pwm_R = computePI(
    targetRPM_R,
    rpmFilt_R,
    integral_R,
    error_R,
    Kp_R,
    Ki_R,
    Kdc_R,
    dt
  );

  pwm_L = computePI(
    targetRPM_L,
    rpmFilt_L,
    integral_L,
    error_L,
    Kp_L,
    Ki_L,
    Kdc_L,
    dt
  );

  if (pwm_R > 0 || pwm_L > 0) {
    digitalWrite(STBY, HIGH);
  } else {
    digitalWrite(STBY, LOW);
  }

  bool forwardRight = targetRPM_R >= 0.0f;
  bool forwardLeft = targetRPM_L >= 0.0f;

  setRightWheel(pwm_R, forwardRight);
  setLeftWheel(pwm_L, forwardLeft);
}

// =====================================================
// 18. UDP PARSER
// =====================================================
VisionState textToVisionState(String stateText) {
  stateText.trim();
  stateText.toUpperCase();

  if (stateText == "FOUND") return VISION_FOUND;
  if (stateText == "HOLD") return VISION_HOLD;
  if (stateText == "LOST") return VISION_LOST;

  return VISION_UNKNOWN;
}

bool parseVisionPacket(String packet) {
  packet.trim();

  int comma1 = packet.indexOf(',');
  int comma2 = packet.indexOf(',', comma1 + 1);
  int comma3 = packet.indexOf(',', comma2 + 1);

  if (comma1 < 0 || comma2 < 0 || comma3 < 0) {
    return false;
  }

  String stateText = packet.substring(0, comma1);
  String idText = packet.substring(comma1 + 1, comma2);
  String cxText = packet.substring(comma2 + 1, comma3);
  String areaText = packet.substring(comma3 + 1);

  stateText.trim();
  idText.trim();
  cxText.trim();
  areaText.trim();

  VisionState parsedState = textToVisionState(stateText);
  if (parsedState == VISION_UNKNOWN) {
    return false;
  }

  int parsedId = idText.toInt();
  int parsedCx = cxText.toInt();
  int parsedArea = areaText.toInt();

  if (parsedState == VISION_FOUND || parsedState == VISION_HOLD) {
    if (parsedCx < 0 || parsedCx > 640) return false;
    if (parsedArea < 0) return false;
  }

  visionState = parsedState;
  markerId = parsedId;

  if (parsedState == VISION_LOST) {
    cx = 0;
    area = 0;
  } else {
    cx = parsedCx;
    area = parsedArea;
  }

  return true;
}

bool receiveUdpPacket() {
  bool receivedValidPacket = false;

  while (true) {
    int packetSize = udp.parsePacket();
    if (packetSize <= 0) break;

    char packetBuffer[128];
    int len = udp.read(packetBuffer, sizeof(packetBuffer) - 1);

    if (len <= 0) continue;

    packetBuffer[len] = '\0';

    latestPacket = String(packetBuffer);
    latestPacket.trim();

    if (parseVisionPacket(latestPacket)) {
      lastPacketTime = millis();
      hasReceivedPacket = true;
      receivedValidPacket = true;

      Serial.print("[UDP] ");
      Serial.println(latestPacket);
    } else {
      Serial.print("[UDP INVALID] ");
      Serial.println(latestPacket);
    }
  }

  return receivedValidPacket;
}

bool isUdpTimeout() {
  if (!hasReceivedPacket) return false;
  return millis() - lastPacketTime > UDP_TIMEOUT_MS;
}

// =====================================================
// 19. VISION BEHAVIOUR
// =====================================================
void handleFound() {
  int errorX = cx - FRAME_CENTER_X;

  if (area > AREA_NEAR_STOP) {
    nearStopActive = true;
    emergencyStop();

    Serial.println("[ACTION] FOUND -> AREA STOP");
    return;
  }

  nearStopActive = false;

  if (abs(errorX) <= CX_DEADZONE) {
    errorX = 0;
  }

  // Không còn PID vision.
  // errorX nhân K_TURN tạo trực tiếp độ chênh target RPM.
  float turnRPM = K_TURN * (float)errorX;
  turnRPM = clampFloat(
    turnRPM,
    -MAX_TURN_RPM,
    MAX_TURN_RPM
  );

  // Giữ đúng công thức đã chốt:
  // left = base - error
  // right = base + error
  float leftTargetRPM = BASE_RPM - turnRPM;
  float rightTargetRPM = BASE_RPM + turnRPM;

  setWheelTargets(leftTargetRPM, rightTargetRPM);
}

void handleHold() {
  // Giữ hành vi code cũ: tiến chậm.
  commandForward(HOLD_RPM);
}

void handleLost() {
  // Giữ hành vi code cũ: quay trái tìm marker.
  commandRotateLeft(SEARCH_RPM);
}

void handleTimeout() {
  emergencyStop();
}

void checkAndHandleState() {
  if (visionState == VISION_FOUND) {
    handleFound();
    return;
  }

  if (nearStopActive) {
    emergencyStop();
    return;
  }

  if (visionState == VISION_HOLD) {
    handleHold();
    return;
  }

  if (visionState == VISION_LOST) {
    handleLost();
    return;
  }

  commandStop();
}

// =====================================================
// 20. LOG
// =====================================================
void printLog() {
  bool okR = fabs(error_R) <= RPM_OK_BAND;
  bool okL = fabs(error_L) <= RPM_OK_BAND;

  Serial.print("[STATUS] state=");
  Serial.print(visionStateToText(visionState));

  Serial.print(" id=");
  Serial.print(markerId);

  Serial.print(" cx=");
  Serial.print(cx);

  Serial.print(" area=");
  Serial.print(area);

  Serial.print(" cmdL=");
  Serial.print(cmdTargetRPM_L, 2);

  Serial.print(" cmdR=");
  Serial.print(cmdTargetRPM_R, 2);

  Serial.print(" targetL=");
  Serial.print(targetRPM_L, 2);

  Serial.print(" targetR=");
  Serial.print(targetRPM_R, 2);

  Serial.print(" rpmL=");
  Serial.print(rpmFilt_L, 2);

  Serial.print(" rpmR=");
  Serial.print(rpmFilt_R, 2);

  Serial.print(" pwmL=");
  Serial.print(pwm_L);

  Serial.print(" pwmR=");
  Serial.print(pwm_R);

  Serial.print(" okL=");
  Serial.print(okL ? 1 : 0);

  Serial.print(" okR=");
  Serial.print(okR ? 1 : 0);

  Serial.print(" nearStop=");
  Serial.print(nearStopActive ? "YES" : "NO");

  Serial.print(" udpAge=");
  if (!hasReceivedPacket) {
    Serial.println("NONE");
  } else {
    Serial.print(millis() - lastPacketTime);
    Serial.println("ms");
  }
}

// =====================================================
// 21. SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  setupPWM();
  emergencyStop();

  pinMode(ENC_RIGHT_A, INPUT_PULLUP);
  pinMode(ENC_RIGHT_B, INPUT_PULLUP);
  pinMode(ENC_LEFT_A, INPUT_PULLUP);
  pinMode(ENC_LEFT_B, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(ENC_RIGHT_A),
    rightEncoderISR,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(ENC_LEFT_A),
    leftEncoderISR,
    CHANGE
  );

  resetCounts();

  WiFi.mode(WIFI_AP);

  bool apStarted = WiFi.softAP(WIFI_SSID, WIFI_PASS);

  if (apStarted) {
    Serial.println("[WIFI] AP started");
    Serial.print("[WIFI] SSID: ");
    Serial.println(WIFI_SSID);
    Serial.print("[WIFI] IP: ");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("[WIFI] AP start failed");
  }

  udp.begin(UDP_PORT);

  Serial.print("[UDP] Listening on port ");
  Serial.println(UDP_PORT);

  unsigned long now = millis();
  lastVisionControlMs = now;
  lastMotorControlMs = now;
  lastPrintMs = now;

  Serial.println("===== ESP32 ARUCO + DUAL WHEEL PI READY =====");
  Serial.println("Motor A = LEFT, Motor B = RIGHT");
  Serial.println("Encoder LEFT = 18/19, RIGHT = 21/22");
}

// =====================================================
// 22. LOOP
// =====================================================
void loop() {
  receiveUdpPacket();

  unsigned long now = millis();

  // Tầng vision/state: 100 ms.
  if (isUdpTimeout()) {
    handleTimeout();
  } else if (now - lastVisionControlMs >= VISION_CONTROL_MS) {
    lastVisionControlMs = now;
    checkAndHandleState();
  }

  // Tầng PI encoder: 50 ms, chạy độc lập với UDP.
  if (now - lastMotorControlMs >= MOTOR_CONTROL_MS) {
    unsigned long dtMs = now - lastMotorControlMs;
    lastMotorControlMs = now;

    float dt = dtMs / 1000.0f;

    updateRPM(dt);
    updateTargetRamp(dt);
    updateMotorControl(dt);
  }

  if (now - lastPrintMs >= PRINT_MS) {
    lastPrintMs = now;
    printLog();
  }
}
