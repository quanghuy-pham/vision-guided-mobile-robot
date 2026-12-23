
#include <WiFi.h>
#include <WiFiUdp.h>

// =====================================================
// 1. CẤU HÌNH WIFI + UDP
// =====================================================

const char* WIFI_SSID = "RobotVisionLab";
const char* WIFI_PASS = "change-me-robot";

const int UDP_PORT = 4210;

WiFiUDP udp;

// =====================================================
// 2. CẤU HÌNH TIMEOUT + CHU KỲ ĐIỀU KHIỂN
// =====================================================

// App Android đang gửi UDP khoảng mỗi 100 ms.
// Nếu ESP32 không nhận gói quá 700 ms thì coi là TIMEOUT.
const unsigned long UDP_TIMEOUT_MS = 700;

// Motor/PID chỉ cập nhật mỗi 100 ms để giảm giật.
const unsigned long CONTROL_INTERVAL_MS = 100;

unsigned long lastPacketTime = 0;
unsigned long lastControlTime = 0;

// =====================================================
// 3. CẤU TRÚC STATE TỪ APP ANDROID
// =====================================================
//
// App gửi:
// FOUND,7,cx,area
// HOLD,7,cx,area
// LOST,0,0,0
//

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
// 4. CẤU HÌNH TB6612FNG
// =====================================================
//
// ĐÃ CHỐT THEO XE THỰC TẾ:
//
// Motor A = bánh phải
// Motor B = bánh trái
//
// leftSpeed  -> Motor B -> bánh trái
// rightSpeed -> Motor A -> bánh phải
//
// speed > 0 = xe tiến
// speed < 0 = xe lùi
// speed = 0 = dừng
//
// Xe thực tế đã test:
// cả 2 motor bị ngược so với quy ước phần mềm.
// Vì vậy bắt buộc:
//
// INVERT_A = true
// INVERT_B = true
//

#define STBY_PIN 25

#define PWMA_PIN 26
#define AIN1_PIN 27
#define AIN2_PIN 14

#define PWMB_PIN 32
#define BIN1_PIN 33
#define BIN2_PIN 4

bool INVERT_A = true;   // Motor A = bánh phải, đã xác nhận cần đảo
bool INVERT_B = true;   // Motor B = bánh trái, đã xác nhận cần đảo

// =====================================================
// 5. CẤU HÌNH ĐIỀU KHIỂN FOUND / HOLD / LOST
// =====================================================
//
// App xử lý frame khoảng 640 px chiều ngang.
// Tâm ảnh tạm lấy là 320.
//

const int FRAME_CENTER_X = 320;
const int CX_DEADZONE = 35;

// Xe tiến tới marker thì area sẽ tăng dần.
// Khi area vượt ngưỡng này thì xe dừng chắc chắn.
//
// Bố từng đo area khoảng 300 -> 105000.
// Tạm đặt 90000.
// Nếu dừng quá xa: tăng lên 100000.
// Nếu dừng quá gần: giảm xuống 70000-80000.
const int AREA_NEAR_STOP = 90000;

// Tốc độ cơ bản
int foundBaseSpeed = 120;
int holdSpeed = 70;
int searchSpeed = 80;

// =====================================================
// 6. CẤU HÌNH PID THEO CX
// =====================================================
//
// PID chỉ điều khiển hướng trái/phải theo cx.
// area chỉ dùng để dừng khi quá gần.
//

float Kp = 0.22;
float Ki = 0.0;
float Kd = 0.08;

float pidIntegral = 0.0;
float lastErrorX = 0.0;
unsigned long lastPidTime = 0;

const int MAX_PID_CORRECTION = 80;
const float INTEGRAL_LIMIT = 300.0;

// Nếu true thì xe bị khóa dừng do quá gần marker.
bool nearStopActive = false;

// =====================================================
// 7. SETUP CHÍNH
// =====================================================

void setup() {
  setupSerial();
  setupWiFiAP();
  setupUDP();
  setupMotorPins();

  Serial.println();
  Serial.println("===== ESP32 CAR + ARUCO PID CONTROL STARTED =====");
  Serial.println("Motor A = RIGHT wheel");
  Serial.println("Motor B = LEFT wheel");
  Serial.println("INVERT_A = true");
  Serial.println("INVERT_B = true");
  Serial.println("UDP receive continuously, motor updates by control interval.");
}

// =====================================================
// 8. LOOP CHÍNH
// =====================================================
//
// Luồng:
// 1. Nhận UDP liên tục để luôn có dữ liệu mới nhất.
// 2. Nếu mất UDP quá 700 ms thì dừng ngay.
// 3. Nếu chưa tới CONTROL_INTERVAL_MS thì giữ lệnh motor cũ.
// 4. Khi tới chu kỳ điều khiển thì mới tính PID/motor.
//

void loop() {
  receiveUdpPacket();

  if (isUdpTimeout()) {
    handleTimeout();
    printStatus();
    return;
  }

  unsigned long now = millis();

  if (now - lastControlTime >= CONTROL_INTERVAL_MS) {
    lastControlTime = now;
    checkAndHandleState();
  }

  printStatus();
}

// =====================================================
// 9. SETUP SERIAL
// =====================================================

void setupSerial() {
  Serial.begin(115200);
  delay(500);
}

// =====================================================
// 10. SETUP WIFI AP
// =====================================================

void setupWiFiAP() {
  WiFi.mode(WIFI_AP);

  bool apStarted = WiFi.softAP(WIFI_SSID, WIFI_PASS);

  if (apStarted) {
    Serial.println("[WIFI] AP started successfully");

    Serial.print("[WIFI] SSID: ");
    Serial.println(WIFI_SSID);

    Serial.print("[WIFI] Password: ");

    Serial.print("[WIFI] ESP32 IP: ");
    Serial.println(WiFi.softAPIP());
  } 
  else {
    Serial.println("[WIFI] Failed to start AP");
  }
}

// =====================================================
// 11. SETUP UDP
// =====================================================

void setupUDP() {
  udp.begin(UDP_PORT);

  Serial.print("[UDP] Listening on port: ");
  Serial.println(UDP_PORT);
}

// =====================================================
// 12. SETUP MOTOR PINS
// =====================================================

void setupMotorPins() {
  pinMode(STBY_PIN, OUTPUT);

  pinMode(PWMA_PIN, OUTPUT);
  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);

  pinMode(PWMB_PIN, OUTPUT);
  pinMode(BIN1_PIN, OUTPUT);
  pinMode(BIN2_PIN, OUTPUT);

  digitalWrite(STBY_PIN, HIGH);

  stopMotors();

  Serial.println("[MOTOR] TB6612FNG pins initialized");
  Serial.println("[MOTOR] STBY = HIGH");
}

// =====================================================
// 13. NHẬN GÓI UDP LIÊN TỤC
// =====================================================
//
// Gói mới nhất sẽ ghi đè state/cx/area.
// Motor không xử lý ngay trong hàm này.
// Motor chỉ xử lý trong checkAndHandleState()
// theo CONTROL_INTERVAL_MS.
//

bool receiveUdpPacket() {
  bool receivedValidPacket = false;

  while (true) {
    int packetSize = udp.parsePacket();

    if (packetSize <= 0) {
      break;
    }

    char packetBuffer[128];

    int len = udp.read(packetBuffer, sizeof(packetBuffer) - 1);
    if (len <= 0) {
      continue;
    }

    packetBuffer[len] = '\0';

    latestPacket = String(packetBuffer);
    latestPacket.trim();

    bool ok = parseVisionPacket(latestPacket);

    if (ok) {
      lastPacketTime = millis();
      receivedValidPacket = true;

      Serial.print("[UDP] Received: ");
      Serial.println(latestPacket);
    } 
    else {
      Serial.print("[UDP] Invalid packet: ");
      Serial.println(latestPacket);
    }
  }

  return receivedValidPacket;
}

// =====================================================
// 14. PARSE GÓI VISION TỪ APP
// =====================================================
//
// Dạng gói hợp lệ:
// FOUND,7,cx,area
// HOLD,7,cx,area
// LOST,0,0,0
//

bool parseVisionPacket(String packet) {
  packet.trim();

  int comma1 = packet.indexOf(',');
  int comma2 = packet.indexOf(',', comma1 + 1);
  int comma3 = packet.indexOf(',', comma2 + 1);

  if (comma1 < 0 || comma2 < 0 || comma3 < 0) {
    return false;
  }

  String stateText = packet.substring(0, comma1);
  String idText    = packet.substring(comma1 + 1, comma2);
  String cxText    = packet.substring(comma2 + 1, comma3);
  String areaText  = packet.substring(comma3 + 1);

  stateText.trim();
  idText.trim();
  cxText.trim();
  areaText.trim();

  VisionState parsedState = textToVisionState(stateText);

  if (parsedState == VISION_UNKNOWN) {
    return false;
  }

  visionState = parsedState;
  markerId = idText.toInt();
  cx = cxText.toInt();
  area = areaText.toInt();

  return true;
}

// =====================================================
// 15. CHUYỂN TEXT THÀNH STATE
// =====================================================

VisionState textToVisionState(String stateText) {
  stateText.trim();
  stateText.toUpperCase();

  if (stateText == "FOUND") {
    return VISION_FOUND;
  }

  if (stateText == "HOLD") {
    return VISION_HOLD;
  }

  if (stateText == "LOST") {
    return VISION_LOST;
  }

  return VISION_UNKNOWN;
}

// =====================================================
// 16. KIỂM TRA TIMEOUT UDP
// =====================================================

bool isUdpTimeout() {
  if (lastPacketTime == 0) {
    return false;
  }

  unsigned long now = millis();
  unsigned long dt = now - lastPacketTime;

  return dt > UDP_TIMEOUT_MS;
}

// =====================================================
// 17. KIỂM TRA STATE VÀ GỌI HÀM HÀNH VI
// =====================================================
//
// Hàm này chỉ chạy theo CONTROL_INTERVAL_MS.
// Không chạy theo từng gói UDP.
//

void checkAndHandleState() {
  // FOUND được xử lý trước nearStopActive để nếu marker đã ra xa lại
  // thì handleFound() có thể mở khóa nearStopActive.
  if (visionState == VISION_FOUND) {
    handleFound();
    return;
  }

  // Nếu đã khóa dừng vì quá gần thì không cho LOST xoay.
  if (nearStopActive) {
    stopMotors();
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

  stopMotors();
}

// =====================================================
// 18. HÀM XỬ LÝ FOUND
// =====================================================
//
// FOUND:
// - area chưa quá gần -> xe tiến tới marker.
// - cx lệch trái -> rẽ trái.
// - cx lệch phải -> rẽ phải.
// - area quá lớn -> dừng chắc chắn.
//

void handleFound() {
  int errorX = cx - FRAME_CENTER_X;

  Serial.println("[ACTION] FOUND -> PID cx + forward to ArUco");

  Serial.print("[FOUND DATA] id=");
  Serial.print(markerId);

  Serial.print(" | cx=");
  Serial.print(cx);

  Serial.print(" | area=");
  Serial.print(area);

  Serial.print(" | errorX=");
  Serial.println(errorX);

  // =====================================================
  // 1. DỪNG CHẮC CHẮN KHI ĐÃ QUÁ GẦN
  // =====================================================

  if (area > AREA_NEAR_STOP) {
    nearStopActive = true;
    resetPid();

    Serial.println("[FOUND SAFETY] AREA TOO NEAR -> LOCK STOP");
    stopMotors();
    return;
  }

  // Nếu vẫn FOUND và area đã an toàn thì mở khóa.
  nearStopActive = false;

  // =====================================================
  // 2. MARKER GẦN TÂM ẢNH -> TIẾN THẲNG
  // =====================================================

  if (abs(errorX) <= CX_DEADZONE) {
    resetPid();

    Serial.println("[PID MOVE] CENTER -> forward");
    motorDrive(foundBaseSpeed, foundBaseSpeed);
    return;
  }

  // =====================================================
  // 3. MARKER LỆCH -> PID RẼ TRÁI/PHẢI
  // =====================================================

  float correction = computePidCx(errorX);

  int leftSpeed  = foundBaseSpeed - correction;
  int rightSpeed = foundBaseSpeed + correction;

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  Serial.print("[PID] errorX=");
  Serial.print(errorX);

  Serial.print(" | correction=");
  Serial.print(correction);

  Serial.print(" | left=");
  Serial.print(leftSpeed);

  Serial.print(" | right=");
  Serial.println(rightSpeed);

  motorDrive(leftSpeed, rightSpeed);
}

// =====================================================
// 19. TÍNH PID THEO CX
// =====================================================
//
// errorX = cx - FRAME_CENTER_X
//
// Marker lệch trái:
// cx < center -> errorX âm
// correction âm
// leftSpeed nhỏ hơn, rightSpeed lớn hơn
// -> xe rẽ trái
//
// Marker lệch phải:
// cx > center -> errorX dương
// correction dương
// leftSpeed lớn hơn, rightSpeed nhỏ hơn
// -> xe rẽ phải
//

float computePidCx(int errorX) {
  unsigned long now = millis();

  if (lastPidTime == 0) {
    lastPidTime = now;
    lastErrorX = errorX;

    float output = Kp * errorX;
    output = constrain(output, -MAX_PID_CORRECTION, MAX_PID_CORRECTION);
    return output;
  }

  float dt = (now - lastPidTime) / 1000.0;

  if (dt <= 0.0) {
    dt = 0.001;
  }

  lastPidTime = now;

  pidIntegral += errorX * dt;
  pidIntegral = constrain(pidIntegral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  float derivative = (errorX - lastErrorX) / dt;
  lastErrorX = errorX;

  float output = Kp * errorX + Ki * pidIntegral + Kd * derivative;

  output = constrain(output, -MAX_PID_CORRECTION, MAX_PID_CORRECTION);

  return output;
}

// =====================================================
// 20. RESET PID
// =====================================================

void resetPid() {
  pidIntegral = 0.0;
  lastErrorX = 0.0;
  lastPidTime = 0;
}

// =====================================================
// 21. HÀM XỬ LÝ HOLD
// =====================================================
//
// HOLD -> giảm tốc.
// Nếu muốn an toàn hơn, đổi moveForward(holdSpeed) thành stopMotors().
//

void handleHold() {
  resetPid();

  Serial.println("[ACTION] HOLD -> slow forward");

  Serial.print("[HOLD DATA] id=");
  Serial.print(markerId);

  Serial.print(" | cx=");
  Serial.print(cx);

  Serial.print(" | area=");
  Serial.println(area);

  moveForward(holdSpeed);
}

// =====================================================
// 22. HÀM XỬ LÝ LOST
// =====================================================
//
// LOST -> xoay chậm tìm marker.
// Không chạy nếu nearStopActive = true.
//

void handleLost() {
  resetPid();

  static unsigned long lastLostPrintTime = 0;
  const unsigned long LOST_PRINT_INTERVAL_MS = 500;

  if (millis() - lastLostPrintTime >= LOST_PRINT_INTERVAL_MS) {
    lastLostPrintTime = millis();
    Serial.println("[ACTION] LOST -> rotate search");
  }

  rotateSearchSlowly();
}

// =====================================================
// 23. HÀM XỬ LÝ TIMEOUT
// =====================================================
//
// TIMEOUT UDP -> dừng bắt buộc.
//

void handleTimeout() {
  resetPid();

  static unsigned long lastTimeoutPrintTime = 0;
  const unsigned long TIMEOUT_PRINT_INTERVAL_MS = 500;

  if (millis() - lastTimeoutPrintTime >= TIMEOUT_PRINT_INTERVAL_MS) {
    lastTimeoutPrintTime = millis();
    Serial.println("[ACTION] TIMEOUT -> emergency stop");
  }

  stopMotors();
}

// =====================================================
// 24. MOTOR LOW-LEVEL: MOTOR A = BÁNH PHẢI
// =====================================================
//
// Motor A = bánh phải.
//
// speed > 0 = tiến theo quy ước phần mềm.
// speed < 0 = lùi theo quy ước phần mềm.
// speed = 0 = dừng.
//
// INVERT_A = true vì motor thực tế bị ngược.
//

void setMotorA(int speed) {
  speed = constrain(speed, -255, 255);

  if (INVERT_A) {
    speed = -speed;
  }

  if (speed > 0) {
    digitalWrite(AIN1_PIN, HIGH);
    digitalWrite(AIN2_PIN, LOW);
    analogWrite(PWMA_PIN, speed);
  }
  else if (speed < 0) {
    digitalWrite(AIN1_PIN, LOW);
    digitalWrite(AIN2_PIN, HIGH);
    analogWrite(PWMA_PIN, -speed);
  }
  else {
    digitalWrite(AIN1_PIN, LOW);
    digitalWrite(AIN2_PIN, LOW);
    analogWrite(PWMA_PIN, 0);
  }
}

// =====================================================
// 25. MOTOR LOW-LEVEL: MOTOR B = BÁNH TRÁI
// =====================================================
//
// Motor B = bánh trái.
//
// speed > 0 = tiến theo quy ước phần mềm.
// speed < 0 = lùi theo quy ước phần mềm.
// speed = 0 = dừng.
//
// INVERT_B = true vì motor thực tế bị ngược.
//

void setMotorB(int speed) {
  speed = constrain(speed, -255, 255);

  if (INVERT_B) {
    speed = -speed;
  }

  if (speed > 0) {
    digitalWrite(BIN1_PIN, HIGH);
    digitalWrite(BIN2_PIN, LOW);
    analogWrite(PWMB_PIN, speed);
  }
  else if (speed < 0) {
    digitalWrite(BIN1_PIN, LOW);
    digitalWrite(BIN2_PIN, HIGH);
    analogWrite(PWMB_PIN, -speed);
  }
  else {
    digitalWrite(BIN1_PIN, LOW);
    digitalWrite(BIN2_PIN, LOW);
    analogWrite(PWMB_PIN, 0);
  }
}

// =====================================================
// 26. MOTOR HIGH-LEVEL
// =====================================================
//
// Quy ước đã chốt:
//
// leftSpeed  -> Motor B -> bánh trái
// rightSpeed -> Motor A -> bánh phải
//
// speed > 0 = xe tiến
// speed < 0 = xe lùi
// speed = 0 = dừng
//

void motorDrive(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  setMotorB(leftSpeed);   // bánh trái
  setMotorA(rightSpeed);  // bánh phải
}

void moveForward(int speed) {
  speed = constrain(speed, 0, 255);
  motorDrive(speed, speed);
}

void moveBackward(int speed) {
  speed = constrain(speed, 0, 255);
  motorDrive(-speed, -speed);
}

void rotateLeft(int speed) {
  speed = constrain(speed, 0, 255);

  // Quay trái tại chỗ:
  // bánh trái lùi, bánh phải tiến
  motorDrive(-speed, speed);
}

void rotateRight(int speed) {
  speed = constrain(speed, 0, 255);

  // Quay phải tại chỗ:
  // bánh trái tiến, bánh phải lùi
  motorDrive(speed, -speed);
}

void rotateSearchSlowly() {
  rotateLeft(searchSpeed);
}

void stopMotors() {
  setMotorA(0);
  setMotorB(0);
}

void stopCar() {
  stopMotors();
}

// =====================================================
// 27. IN TRẠNG THÁI DEBUG
// =====================================================

void printStatus() {
  static unsigned long lastPrintTime = 0;
  const unsigned long PRINT_INTERVAL_MS = 500;

  unsigned long now = millis();

  if (now - lastPrintTime < PRINT_INTERVAL_MS) {
    return;
  }

  lastPrintTime = now;

  Serial.print("[STATUS] state=");
  Serial.print(visionStateToText(visionState));

  Serial.print(" | id=");
  Serial.print(markerId);

  Serial.print(" | cx=");
  Serial.print(cx);

  Serial.print(" | area=");
  Serial.print(area);

  Serial.print(" | lastPacketAge=");

  if (lastPacketTime == 0) {
    Serial.print("NONE");
  } 
  else {
    Serial.print(now - lastPacketTime);
    Serial.print("ms");
  }

  Serial.print(" | controlInterval=");
  Serial.print(CONTROL_INTERVAL_MS);

  Serial.print(" | centerX=");
  Serial.print(FRAME_CENTER_X);

  Serial.print(" | deadzone=");
  Serial.print(CX_DEADZONE);

  Serial.print(" | areaNearStop=");
  Serial.print(AREA_NEAR_STOP);

  Serial.print(" | nearStop=");
  Serial.print(nearStopActive ? "YES" : "NO");

  Serial.print(" | base=");
  Serial.print(foundBaseSpeed);

  Serial.print(" | Kp=");
  Serial.print(Kp);

  Serial.print(" | Ki=");
  Serial.print(Ki);

  Serial.print(" | Kd=");
  Serial.print(Kd);

  Serial.print(" | holdSpeed=");
  Serial.print(holdSpeed);

  Serial.print(" | searchSpeed=");
  Serial.print(searchSpeed);

  Serial.print(" | invertA=");
  Serial.print(INVERT_A ? "true" : "false");

  Serial.print(" | invertB=");
  Serial.print(INVERT_B ? "true" : "false");

  Serial.println();
}

// =====================================================
// 28. CHUYỂN STATE THÀNH TEXT ĐỂ IN SERIAL
// =====================================================

const char* visionStateToText(VisionState state) {
  switch (state) {
    case VISION_FOUND:
      return "FOUND";

    case VISION_HOLD:
      return "HOLD";

    case VISION_LOST:
      return "LOST";

    default:
      return "UNKNOWN";
  }
}

