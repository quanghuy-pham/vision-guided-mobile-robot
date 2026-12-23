#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <LittleFS.h>

// =====================================================
// 1. CẤU HÌNH WIFI + UDP
// =====================================================

const char* WIFI_SSID = "RobotVisionLab";
const char* WIFI_PASS = "change-me-robot";

const int UDP_PORT = 4210;

WiFiUDP udp;
WebServer server(80);

// =====================================================
// 2. CẤU HÌNH THÍ NGHIỆM CONTROL_INTERVAL_MS
// =====================================================
//
// Mục tiêu thí nghiệm:
// - Giữ nguyên PID, tốc độ, logic HOLD/LOST/TIMEOUT.
// - ESP32 vẫn nhận UDP liên tục.
// - Chỉ thay đổi thời gian cập nhật PID/motor: CONTROL_INTERVAL_MS.
// - LOG_INTERVAL_MS luôn giữ 100 ms.
// - Mỗi giá trị CONTROL_INTERVAL_MS ghi vào một file CSV riêng.
//
// Các lần test đề xuất:
//
// 50 ms:
// const char* CSV_FILENAME = "/control_50ms.csv";
// const unsigned long CONTROL_INTERVAL_MS = 50;
//
// 100 ms:
// const char* CSV_FILENAME = "/control_100ms.csv";
// const unsigned long CONTROL_INTERVAL_MS = 100;
//
// 150 ms:
// const char* CSV_FILENAME = "/control_150ms.csv";
// const unsigned long CONTROL_INTERVAL_MS = 150;
//
// 200 ms:
// const char* CSV_FILENAME = "/control_200ms.csv";
// const unsigned long CONTROL_INTERVAL_MS = 200;
//
// CSV format:
// time_ms,state,cx,errorX,area
//

const char* CSV_FILENAME = "/control_300ms.csv";

// =====================================================
// 3. CẤU HÌNH TIMEOUT + CHU KỲ
// =====================================================

// Nếu quá thời gian này không có UDP hợp lệ thì coi là TIMEOUT và dừng xe.
const unsigned long UDP_TIMEOUT_MS = 700;

// Thời gian cập nhật PID/motor.
// Đây là biến thí nghiệm chính.
const unsigned long CONTROL_INTERVAL_MS = 300;

// Chu kỳ ghi CSV.
// Không đổi trong mọi lần test.
const unsigned long LOG_INTERVAL_MS = 100;

unsigned long lastPacketTime = 0;
unsigned long lastControlTime = 0;
unsigned long lastLogTime = 0;

// Mốc thời gian tính từ lúc bắt đầu test.
// Khi bấm "Xóa dữ liệu cũ", mốc này reset về 0.
unsigned long testStartTime = 0;

// =====================================================
// 4. CẤU TRÚC STATE TỪ APP ANDROID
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
// 5. CẤU HÌNH TB6612FNG
// =====================================================
//
// Motor A = bánh phải
// Motor B = bánh trái
//
// leftSpeed  -> Motor B
// rightSpeed -> Motor A
//
// speed > 0 = xe tiến
// speed < 0 = xe lùi
// speed = 0 = dừng
//

#define STBY_PIN 25

#define PWMA_PIN 26
#define AIN1_PIN 27
#define AIN2_PIN 14

#define PWMB_PIN 32
#define BIN1_PIN 33
#define BIN2_PIN 4

bool INVERT_A = true;   // Motor A = bánh phải
bool INVERT_B = true;   // Motor B = bánh trái

// =====================================================
// 6. CẤU HÌNH ĐIỀU KHIỂN
// =====================================================

const int FRAME_CENTER_X = 320;
const int CX_DEADZONE = 35;
const int AREA_NEAR_STOP = 90000;

// Giữ nguyên trong toàn bộ thí nghiệm CONTROL_INTERVAL_MS.
int foundBaseSpeed = 120;
int holdSpeed = 70;
int searchSpeed = 80;

// =====================================================
// 7. CẤU HÌNH PID THEO CX
// =====================================================
//
// Đây là bộ PID đã chọn từ thí nghiệm trước.
// Trong thí nghiệm CONTROL_INTERVAL_MS, giữ nguyên Kp, Ki, Kd.
// Ki = 0.
//

float Kp = 0.4;
float Ki = 0.0;
float Kd = 0.0;

float pidIntegral = 0.0;
float lastErrorX = 0.0;
unsigned long lastPidTime = 0;

const int MAX_PID_CORRECTION = 80;
const float INTEGRAL_LIMIT = 300.0;

// Nếu xe rẽ ngược so với marker, đổi PID_DIRECTION từ 1 thành -1.
const int PID_DIRECTION = 1;

bool nearStopActive = false;

// =====================================================
// 8. SETUP
// =====================================================

void setup() {
  setupSerial();
  setupLittleFS();
  setupWiFiAP();
  setupUDP();
  setupMotorPins();
  setupWebServer();

  testStartTime = millis();

  createCsvIfNeeded();

  Serial.println();
  Serial.println("===== ESP32 ARUCO CONTROL INTERVAL LOGGER STARTED =====");

  Serial.print("[CSV] File: ");
  Serial.println(CSV_FILENAME);

  Serial.print("[UDP] Port: ");
  Serial.println(UDP_PORT);

  Serial.print("[CONTROL] Interval: ");
  Serial.print(CONTROL_INTERVAL_MS);
  Serial.println(" ms");

  Serial.print("[LOG] Interval: ");
  Serial.print(LOG_INTERVAL_MS);
  Serial.println(" ms");

  Serial.println("[MODE] Test CONTROL_INTERVAL_MS, PID is fixed");
}

// =====================================================
// 9. LOOP
// =====================================================
//
// Luồng chính:
// 1. Web server để tải/xóa CSV.
// 2. Nhận UDP liên tục.
// 3. Nếu UDP timeout thì dừng xe.
// 4. Cập nhật PID/motor theo CONTROL_INTERVAL_MS.
// 5. Ghi CSV theo LOG_INTERVAL_MS = 100 ms.
//
// Lưu ý:
// - Không làm chậm receiveUdpPacket().
// - CONTROL_INTERVAL_MS chỉ ảnh hưởng đến cập nhật điều khiển.
// - LOG_INTERVAL_MS không đổi.
//

void loop() {
  server.handleClient();

  // ESP32 vẫn nhận UDP liên tục.
  receiveUdpPacket();

  if (isUdpTimeout()) {
    handleTimeout();
    logCsvPeriodic(true);
    return;
  }

  unsigned long now = millis();

  // PID/motor chỉ cập nhật theo CONTROL_INTERVAL_MS.
  if (now - lastControlTime >= CONTROL_INTERVAL_MS) {
    lastControlTime = now;
    checkAndHandleState();
  }

  // CSV luôn ghi theo LOG_INTERVAL_MS.
  logCsvPeriodic(false);
}

// =====================================================
// 10. SETUP SERIAL
// =====================================================

void setupSerial() {
  Serial.begin(115200);
  delay(500);
}

// =====================================================
// 11. SETUP LITTLEFS
// =====================================================

void setupLittleFS() {
  if (!LittleFS.begin(true)) {
    Serial.println("[LittleFS] Mount failed");
    return;
  }

  Serial.println("[LittleFS] Mounted");
}

// =====================================================
// 12. SETUP WIFI AP
// =====================================================

void setupWiFiAP() {
  WiFi.mode(WIFI_AP);

  bool apStarted = WiFi.softAP(WIFI_SSID, WIFI_PASS);

  if (apStarted) {
    Serial.println("[WIFI] AP started");
    Serial.print("[WIFI] SSID: ");
    Serial.println(WIFI_SSID);
    Serial.print("[WIFI] Password: ");
    Serial.print("[WIFI] IP: ");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("[WIFI] Failed to start AP");
  }
}

// =====================================================
// 13. SETUP UDP
// =====================================================

void setupUDP() {
  udp.begin(UDP_PORT);

  Serial.print("[UDP] Listening on port ");
  Serial.println(UDP_PORT);
}

// =====================================================
// 14. SETUP MOTOR PINS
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

  Serial.println("[MOTOR] TB6612FNG ready");
}

// =====================================================
// 15. SETUP WEB SERVER
// =====================================================

void setupWebServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/download", HTTP_GET, handleDownload);
  server.on("/clear", HTTP_GET, handleClear);

  server.begin();

  Serial.println("[WEB] Server started at http://192.168.4.1");
}

// =====================================================
// 16. WEB PAGE
// =====================================================

void handleRoot() {
  String html = "";
  html += "<!DOCTYPE html>";
  html += "<html>";
  html += "<head>";
  html += "<meta charset='utf-8'>";
  html += "<title>ESP32 Control Interval CSV Logger</title>";
  html += "<style>";
  html += "body{font-family:Arial;text-align:center;margin-top:40px;}";
  html += ".btn{padding:18px;margin:10px;display:block;font-size:20px;text-decoration:none;border-radius:8px;}";
  html += ".download{background:#2d89ef;color:white;}";
  html += ".clear{background:#d9534f;color:white;}";
  html += ".box{border:1px solid #ccc;padding:15px;margin:15px auto;width:360px;border-radius:8px;}";
  html += ".note{font-size:14px;color:#555;margin:15px auto;width:360px;line-height:1.5;}";
  html += "</style>";
  html += "</head>";
  html += "<body>";

  html += "<h1>ESP32 Control Interval Logger</h1>";

  html += "<div class='box'>";

  html += "<p><b>CSV file:</b> ";
  html += CSV_FILENAME;
  html += "</p>";

  html += "<p><b>Kp:</b> ";
  html += String(Kp, 4);
  html += "</p>";

  html += "<p><b>Ki:</b> ";
  html += String(Ki, 4);
  html += "</p>";

  html += "<p><b>Kd:</b> ";
  html += String(Kd, 4);
  html += "</p>";

  html += "<p><b>Base speed:</b> ";
  html += String(foundBaseSpeed);
  html += "</p>";

  html += "<p><b>Control interval:</b> ";
  html += String(CONTROL_INTERVAL_MS);
  html += " ms</p>";

  html += "<p><b>Log interval:</b> ";
  html += String(LOG_INTERVAL_MS);
  html += " ms</p>";

  html += "<p><b>UDP port:</b> ";
  html += String(UDP_PORT);
  html += "</p>";

  html += "</div>";

  html += "<a href='/download' class='btn download'>Tai file CSV</a>";
  html += "<a href='/clear' class='btn clear'>Xoa du lieu cu</a>";

  html += "<div class='note'>";
  html += "Thi nghiem nay chi thay doi CONTROL_INTERVAL_MS. ";
  html += "UDP van nhan lien tuc, CSV van ghi moi 100 ms.";
  html += "<br>";
  html += "Ket noi WiFi ESP32_CAR, sau do vao 192.168.4.1";
  html += "</div>";

  html += "</body>";
  html += "</html>";

  server.send(200, "text/html", html);
}

void handleDownload() {
  if (!LittleFS.exists(CSV_FILENAME)) {
    server.send(404, "text/plain", "CSV file not found");
    return;
  }

  File file = LittleFS.open(CSV_FILENAME, "r");

  if (!file) {
    server.send(500, "text/plain", "Cannot open CSV file");
    return;
  }

  server.streamFile(file, "text/csv");
  file.close();
}

void handleClear() {
  if (LittleFS.exists(CSV_FILENAME)) {
    LittleFS.remove(CSV_FILENAME);
  }

  File file = LittleFS.open(CSV_FILENAME, FILE_WRITE);

  if (file) {
    file.println("time_ms,state,cx,errorX,area");
    file.close();
  }

  resetPid();

  lastLogTime = 0;
  lastControlTime = 0;
  testStartTime = millis();

  server.sendHeader("Location", "/");
  server.send(303);
}

// =====================================================
// 17. TẠO FILE CSV NẾU CHƯA CÓ
// =====================================================

void createCsvIfNeeded() {
  if (LittleFS.exists(CSV_FILENAME)) {
    return;
  }

  File file = LittleFS.open(CSV_FILENAME, FILE_WRITE);

  if (!file) {
    Serial.println("[CSV] Cannot create file");
    return;
  }

  file.println("time_ms,state,cx,errorX,area");
  file.close();

  Serial.println("[CSV] Created new CSV file");
}

// =====================================================
// 18. GHI CSV
// =====================================================
//
// CSV format:
// time_ms,state,cx,errorX,area
//
// Quy tắc errorX:
// - FOUND: errorX = cx - 320
// - HOLD : errorX = cx - 320, state vẫn là HOLD
// - LOST : errorX để trống, không ghi 0, không ghi -320
//

void logCsvPeriodic(bool forceLostDueToTimeout) {
  unsigned long now = millis();

  if (now - lastLogTime < LOG_INTERVAL_MS) {
    return;
  }

  lastLogTime = now;

  logCsvLine(forceLostDueToTimeout);
}

void logCsvLine(bool forceLostDueToTimeout) {
  unsigned long timeMs = millis() - testStartTime;

  String line = "";

  if (forceLostDueToTimeout) {
    line = String(timeMs) + ",LOST,0,,0";
    writeCsvLine(line);
    return;
  }

  if (visionState == VISION_FOUND) {
    int errorX = cx - FRAME_CENTER_X;
    line = String(timeMs) + ",FOUND," + String(cx) + "," + String(errorX) + "," + String(area);
    writeCsvLine(line);
    return;
  }

  if (visionState == VISION_HOLD) {
    int errorX = cx - FRAME_CENTER_X;
    line = String(timeMs) + ",HOLD," + String(cx) + "," + String(errorX) + "," + String(area);
    writeCsvLine(line);
    return;
  }

  if (visionState == VISION_LOST) {
    line = String(timeMs) + ",LOST,0,,0";
    writeCsvLine(line);
    return;
  }

  // Nếu chưa nhận packet nào thì coi như LOST để CSV không bị sai.
  line = String(timeMs) + ",LOST,0,,0";
  writeCsvLine(line);
}

void writeCsvLine(String line) {
  Serial.println(line);

  File file = LittleFS.open(CSV_FILENAME, FILE_APPEND);

  if (!file) {
    Serial.println("[CSV] Cannot open file for append");
    return;
  }

  file.println(line);
  file.close();
}

// =====================================================
// 19. NHẬN UDP
// =====================================================
//
// Nhận liên tục tất cả packet đang có.
// Packet mới nhất sẽ ghi đè state/cx/area.
//
// Lưu ý:
// - Không đặt delay ở đây.
// - Không giới hạn nhận UDP theo CONTROL_INTERVAL_MS.
// - CONTROL_INTERVAL_MS chỉ dùng cho PID/motor.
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

      Serial.print("[UDP] ");
      Serial.println(latestPacket);
    } else {
      Serial.print("[UDP INVALID] ");
      Serial.println(latestPacket);
    }
  }

  return receivedValidPacket;
}

// =====================================================
// 20. PARSE PACKET
// =====================================================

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
// 21. KIỂM TRA TIMEOUT UDP
// =====================================================

bool isUdpTimeout() {
  if (lastPacketTime == 0) {
    return false;
  }

  return (millis() - lastPacketTime) > UDP_TIMEOUT_MS;
}

// =====================================================
// 22. STATE CONTROL
// =====================================================
//
// Hàm này chỉ được gọi theo CONTROL_INTERVAL_MS.
//

void checkAndHandleState() {
  if (visionState == VISION_FOUND) {
    handleFound();
    return;
  }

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
// 23. HANDLE FOUND
// =====================================================

void handleFound() {
  int errorX = cx - FRAME_CENTER_X;

  Serial.print("[FOUND] cx=");
  Serial.print(cx);
  Serial.print(" area=");
  Serial.print(area);
  Serial.print(" errorX=");
  Serial.println(errorX);

  // Dừng khi marker quá gần.
  if (area > AREA_NEAR_STOP) {
    nearStopActive = true;
    resetPid();

    Serial.println("[FOUND] AREA_NEAR_STOP -> STOP");
    stopMotors();
    return;
  }

  nearStopActive = false;

  // Nếu marker gần tâm thì tiến thẳng.
  if (abs(errorX) <= CX_DEADZONE) {
    resetPid();

    Serial.println("[FOUND] CENTER -> FORWARD");
    motorDrive(foundBaseSpeed, foundBaseSpeed);
    return;
  }

  // PID chỉnh hướng.
  float correction = computePidCx(errorX);
  correction = PID_DIRECTION * correction;

  int leftSpeed  = foundBaseSpeed - correction;
  int rightSpeed = foundBaseSpeed + correction;

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  Serial.print("[PID] correction=");
  Serial.print(correction);
  Serial.print(" left=");
  Serial.print(leftSpeed);
  Serial.print(" right=");
  Serial.println(rightSpeed);

  motorDrive(leftSpeed, rightSpeed);
}

// =====================================================
// 24. PID THEO CX
// =====================================================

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

void resetPid() {
  pidIntegral = 0.0;
  lastErrorX = 0.0;
  lastPidTime = 0;
}

// =====================================================
// 25. HANDLE HOLD
// =====================================================

void handleHold() {
  resetPid();

  Serial.println("[HOLD] slow forward");

  moveForward(holdSpeed);
}

// =====================================================
// 26. HANDLE LOST
// =====================================================

void handleLost() {
  resetPid();

  Serial.println("[LOST] rotate search");

  rotateSearchSlowly();
}

// =====================================================
// 27. HANDLE TIMEOUT
// =====================================================

void handleTimeout() {
  resetPid();

  Serial.println("[TIMEOUT] stop motors");

  stopMotors();
}

// =====================================================
// 28. MOTOR LOW LEVEL - MOTOR A = BÁNH PHẢI
// =====================================================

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
// 29. MOTOR LOW LEVEL - MOTOR B = BÁNH TRÁI
// =====================================================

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
// 30. MOTOR HIGH LEVEL
// =====================================================
//
// leftSpeed  -> Motor B -> bánh trái
// rightSpeed -> Motor A -> bánh phải
//

void motorDrive(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  setMotorB(leftSpeed);
  setMotorA(rightSpeed);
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

  // Bánh trái lùi, bánh phải tiến.
  motorDrive(-speed, speed);
}

void rotateRight(int speed) {
  speed = constrain(speed, 0, 255);

  // Bánh trái tiến, bánh phải lùi.
  motorDrive(speed, -speed);
}

void rotateSearchSlowly() {
  rotateLeft(searchSpeed);
}

void stopMotors() {
  setMotorA(0);
  setMotorB(0);
}