#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>

// ======================================================
// USER CONFIG - SUA THONG TIN O DAY
// ======================================================

// ---------- WiFi AP ----------
const char* WIFI_SSID = "RobotVisionLab";
const char* WIFI_PASSWORD = "change-me-robot";

// ---------- UDP ----------
const int UDP_PORT = 4210;

// ---------- SAFE MODE ----------
// true  = chi in Serial, khong quay motor that
// false = xuat lenh dieu khien motor that
bool SAFE_MODE_NO_MOTOR = true;

// ---------- TB6612FNG PIN CONFIG ----------
// DAY LA CHAN TAM THOI, SAU NAY SUA THEO DAU NOI THAT CUA BAN.
// Tranh dung GPIO 0, 2, 12, 15 neu chua chac vi co the anh huong boot ESP32.

const int PIN_PWMA = 25;
const int PIN_AIN1 = 26;
const int PIN_AIN2 = 27;

const int PIN_PWMB = 14;
const int PIN_BIN1 = 32;
const int PIN_BIN2 = 33;

const int PIN_STBY = 23;

// ---------- MOTOR MAPPING ----------
// true:  motor trai = kenh A, motor phai = kenh B
// false: motor trai = kenh B, motor phai = kenh A
bool LEFT_MOTOR_IS_CHANNEL_A = true;

// Doi thanh true neu motor quay nguoc chieu mong muon
bool INVERT_LEFT_MOTOR = false;
bool INVERT_RIGHT_MOTOR = false;

// Doi dau PID neu xe quay nguoc huong khi marker lech trai/phai
// Neu marker lech trai ma xe lai quay sang phai, doi TURN_SIGN tu 1 thanh -1.
int TURN_SIGN = 1;

// ======================================================
// CONTROL CONFIG - CO THE SUA TREN WEB
// ======================================================

// Anh xu ly hien tai cua Android thuong khoang 640 px ngang
float centerX = 320.0;

// Chi dung PD truoc, Ki = 0
float Kp = 0.35;
float Kd = 0.06;

// Neu |centerX - cx| nho hon deadzone thi coi nhu da o giua
float cxDeadzone = 25.0;

// Gioi han dau ra quay cua PID
float maxTurnOutput = 90.0;

// Nguong area tam thoi, sau nay do thuc te roi sua
int AREA_FAR = 2500;
int AREA_NEAR = 6500;

// Toc do PWM: -255 den 255
int baseForwardSpeed = 80;
int baseBackwardSpeed = -60;
int searchSpeed = 70;

// Timeout / Lost
unsigned long UDP_TIMEOUT_MS = 500;
unsigned long LOST_WAIT_BEFORE_SEARCH_MS = 500;

// Gioi han PWM tong de an toan luc test
int PWM_LIMIT = 130;

// ======================================================
// GLOBAL OBJECTS
// ======================================================

WiFiUDP udp;
WebServer server(80);

char packetBuffer[255];

// ======================================================
// ROBOT STATE
// ======================================================

enum RobotState {
  STATE_FOUND,
  STATE_HOLD,
  STATE_LOST,
  STATE_TIMEOUT,
  STATE_UNKNOWN
};

RobotState currentState = STATE_LOST;
RobotState previousState = STATE_UNKNOWN;

// Du lieu nhan tu Android
String receivedStateText = "LOST";
int markerId = 0;
int cx = 0;
int area = 0;

// Thoi gian
unsigned long lastUdpTime = 0;
unsigned long lostStartTime = 0;

// PID memory
float lastErrorX = 0.0;
unsigned long lastPidTime = 0;

// Debug
unsigned long lastDebugPrintTime = 0;
const unsigned long DEBUG_PRINT_INTERVAL_MS = 300;

// Luu toc do hien tai
int currentLeftSpeed = 0;
int currentRightSpeed = 0;

// ======================================================
// FUNCTION DECLARATIONS
// ======================================================

void setupWiFiAP();
void setupUdp();
void setupWebServer();
void setupMotorDriver();

void receiveUdpPacket();
bool parseVisionPacket(String packet);
RobotState textToState(String text);
String stateToString(RobotState state);

void updateTimeoutState();
void handleRobotLogic();

void handleFound();
void handleHold();
void handleLost();
void handleTimeout();

float computePidCx();
int computeBaseSpeedFromArea();

void setMotorSpeed(int leftSpeed, int rightSpeed);
void setMotorChannel(int pwmPin, int in1Pin, int in2Pin, int speed, bool invert);
void stopMotors();
void emergencyStop();
void rotateSearchSlowly();

void printControlDebug(int baseSpeed, float turnOutput, int leftSpeed, int rightSpeed);

// Web handlers
void handleRoot();
void handleSetParams();
void handleStatus();
String makeHtmlPage();

// ======================================================
// SETUP
// ======================================================

void setup() {
  Serial.begin(115200);
  delay(500);

  setupMotorDriver();
  setupWiFiAP();
  setupUdp();
  setupWebServer();

  lastUdpTime = millis();
  lostStartTime = millis();
  lastPidTime = millis();

  Serial.println();
  Serial.println("==================================");
  Serial.println("ESP32 Robot ArUco PID(cx) Ready");
  Serial.println("Open web UI: http://192.168.4.1");
  Serial.println("==================================");
}

// ======================================================
// LOOP
// ======================================================

void loop() {
  server.handleClient();

  receiveUdpPacket();
  updateTimeoutState();
  handleRobotLogic();
}

// ======================================================
// WIFI / UDP / WEB SETUP
// ======================================================

void setupWiFiAP() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);

  IPAddress ip = WiFi.softAPIP();

  Serial.print("WiFi AP SSID: ");
  Serial.println(WIFI_SSID);

  Serial.print("WiFi AP IP: ");
  Serial.println(ip);
}

void setupUdp() {
  udp.begin(UDP_PORT);

  Serial.print("UDP listening port: ");
  Serial.println(UDP_PORT);
}

void setupWebServer() {
  server.on("/", handleRoot);
  server.on("/set", handleSetParams);
  server.on("/status", handleStatus);

  server.begin();

  Serial.println("Web server started.");
}

// ======================================================
// MOTOR DRIVER SETUP
// ======================================================

void setupMotorDriver() {
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);

  // Bat TB6612FNG
  digitalWrite(PIN_STBY, HIGH);

  stopMotors();
}

// ======================================================
// UDP RECEIVE + PARSE
// Android gui:
// FOUND,7,cx,area
// HOLD,7,cx,area
// LOST,0,0,0
// ======================================================

void receiveUdpPacket() {
  int packetSize = udp.parsePacket();

  if (packetSize <= 0) {
    return;
  }

  int len = udp.read(packetBuffer, 254);

  if (len > 0) {
    packetBuffer[len] = '\0';
  }

  String packet = String(packetBuffer);
  packet.trim();

  Serial.print("UDP received: ");
  Serial.println(packet);

  bool ok = parseVisionPacket(packet);

  if (ok) {
    lastUdpTime = millis();
  } else {
    Serial.println("Invalid packet. Ignore.");
  }
}

bool parseVisionPacket(String packet) {
  int comma1 = packet.indexOf(',');
  int comma2 = packet.indexOf(',', comma1 + 1);
  int comma3 = packet.indexOf(',', comma2 + 1);

  if (comma1 == -1 || comma2 == -1 || comma3 == -1) {
    return false;
  }

  String s = packet.substring(0, comma1);
  int parsedId = packet.substring(comma1 + 1, comma2).toInt();
  int parsedCx = packet.substring(comma2 + 1, comma3).toInt();
  int parsedArea = packet.substring(comma3 + 1).toInt();

  RobotState parsedState = textToState(s);

  if (parsedState == STATE_UNKNOWN) {
    return false;
  }

  // Check ID
  if (parsedState == STATE_FOUND || parsedState == STATE_HOLD) {
    if (parsedId != 7) {
      Serial.println("Wrong marker ID. Expected ID 7.");
      return false;
    }
  }

  previousState = currentState;
  currentState = parsedState;

  receivedStateText = s;
  markerId = parsedId;
  cx = parsedCx;
  area = parsedArea;

  if (currentState == STATE_LOST && previousState != STATE_LOST) {
    lostStartTime = millis();
  }

  if (currentState == STATE_FOUND && previousState != STATE_FOUND) {
    // Reset PID khi tim lai marker
    lastErrorX = 0.0;
    lastPidTime = millis();
  }

  return true;
}

RobotState textToState(String text) {
  text.trim();

  if (text == "FOUND") return STATE_FOUND;
  if (text == "HOLD") return STATE_HOLD;
  if (text == "LOST") return STATE_LOST;

  return STATE_UNKNOWN;
}

String stateToString(RobotState state) {
  switch (state) {
    case STATE_FOUND: return "FOUND";
    case STATE_HOLD: return "HOLD";
    case STATE_LOST: return "LOST";
    case STATE_TIMEOUT: return "TIMEOUT";
    default: return "UNKNOWN";
  }
}

// ======================================================
// TIMEOUT
// ======================================================

void updateTimeoutState() {
  if (millis() - lastUdpTime > UDP_TIMEOUT_MS) {
    if (currentState != STATE_TIMEOUT) {
      previousState = currentState;
      currentState = STATE_TIMEOUT;
    }
  }
}

// ======================================================
// MAIN LOGIC
// ======================================================

void handleRobotLogic() {
  switch (currentState) {
    case STATE_FOUND:
      handleFound();
      break;

    case STATE_HOLD:
      handleHold();
      break;

    case STATE_LOST:
      handleLost();
      break;

    case STATE_TIMEOUT:
      handleTimeout();
      break;

    default:
      emergencyStop();
      break;
  }
}

// ======================================================
// FOUND:
// - PID(cx) tao turnOutput
// - area tao baseSpeed
// - tron toc do 2 banh
// ======================================================

void handleFound() {
  float turnOutput = computePidCx();
  int baseSpeed = computeBaseSpeedFromArea();

  int leftSpeed = baseSpeed - (int)turnOutput;
  int rightSpeed = baseSpeed + (int)turnOutput;

  leftSpeed = constrain(leftSpeed, -PWM_LIMIT, PWM_LIMIT);
  rightSpeed = constrain(rightSpeed, -PWM_LIMIT, PWM_LIMIT);

  setMotorSpeed(leftSpeed, rightSpeed);

  printControlDebug(baseSpeed, turnOutput, leftSpeed, rightSpeed);
}

// ======================================================
// HOLD:
// - Mat marker tam thoi
// - Du lieu cx/area la du lieu cu
// - Ban dau dung mem de an toan
// ======================================================

void handleHold() {
  stopMotors();

  if (millis() - lastDebugPrintTime > DEBUG_PRINT_INTERVAL_MS) {
    lastDebugPrintTime = millis();
    Serial.println("STATE HOLD -> soft stop. No PID. No search.");
  }
}

// ======================================================
// LOST:
// - Android van gui UDP nhung camera mat marker
// - Dung ngan, sau do quay tai cho tim marker
// ======================================================

void handleLost() {
  unsigned long lostDuration = millis() - lostStartTime;

  if (lostDuration < LOST_WAIT_BEFORE_SEARCH_MS) {
    stopMotors();

    if (millis() - lastDebugPrintTime > DEBUG_PRINT_INTERVAL_MS) {
      lastDebugPrintTime = millis();
      Serial.println("STATE LOST -> wait before search.");
    }
  } else {
    rotateSearchSlowly();

    if (millis() - lastDebugPrintTime > DEBUG_PRINT_INTERVAL_MS) {
      lastDebugPrintTime = millis();
      Serial.println("STATE LOST -> rotate search.");
    }
  }
}

// ======================================================
// TIMEOUT:
// - ESP32 khong nhan UDP nua
// - Dung khan cap
// ======================================================

void handleTimeout() {
  emergencyStop();

  if (millis() - lastDebugPrintTime > DEBUG_PRINT_INTERVAL_MS) {
    lastDebugPrintTime = millis();
    Serial.println("STATE TIMEOUT -> emergency stop. No search.");
  }
}

// ======================================================
// PID(cx)
// output = Kp*error + Kd*dError
// ======================================================

float computePidCx() {
  float errorX = centerX - (float)cx;

  if (abs(errorX) < cxDeadzone) {
    errorX = 0.0;
  }

  unsigned long now = millis();
  float dt = (now - lastPidTime) / 1000.0;

  if (dt <= 0.001) {
    dt = 0.001;
  }

  float dError = (errorX - lastErrorX) / dt;

  float output = Kp * errorX + Kd * dError;

  output = output * TURN_SIGN;
  output = constrain(output, -maxTurnOutput, maxTurnOutput);

  lastErrorX = errorX;
  lastPidTime = now;

  return output;
}

// ======================================================
// AREA -> BASE SPEED
// ======================================================

int computeBaseSpeedFromArea() {
  if (area < AREA_FAR) {
    return baseForwardSpeed;
  }

  if (area > AREA_NEAR) {
    return baseBackwardSpeed;
  }

  // O khoang cach mong muon: khong tien/lui.
  // Neu marker lech tam, PID van co the lam xe xoay tai cho.
  return 0;
}

// ======================================================
// MOTOR CONTROL
// speed: -255 den 255
// speed > 0: tien
// speed < 0: lui
// ======================================================

void setMotorSpeed(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -PWM_LIMIT, PWM_LIMIT);
  rightSpeed = constrain(rightSpeed, -PWM_LIMIT, PWM_LIMIT);

  currentLeftSpeed = leftSpeed;
  currentRightSpeed = rightSpeed;

  if (SAFE_MODE_NO_MOTOR) {
    return;
  }

  if (LEFT_MOTOR_IS_CHANNEL_A) {
    setMotorChannel(PIN_PWMA, PIN_AIN1, PIN_AIN2, leftSpeed, INVERT_LEFT_MOTOR);
    setMotorChannel(PIN_PWMB, PIN_BIN1, PIN_BIN2, rightSpeed, INVERT_RIGHT_MOTOR);
  } else {
    setMotorChannel(PIN_PWMB, PIN_BIN1, PIN_BIN2, leftSpeed, INVERT_LEFT_MOTOR);
    setMotorChannel(PIN_PWMA, PIN_AIN1, PIN_AIN2, rightSpeed, INVERT_RIGHT_MOTOR);
  }
}

void setMotorChannel(int pwmPin, int in1Pin, int in2Pin, int speed, bool invert) {
  speed = constrain(speed, -255, 255);

  if (invert) {
    speed = -speed;
  }

  int pwmValue = abs(speed);

  if (speed > 0) {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, LOW);
  } else if (speed < 0) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
  } else {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
  }

  analogWrite(pwmPin, pwmValue);
}

void stopMotors() {
  setMotorSpeed(0, 0);
}

void emergencyStop() {
  setMotorSpeed(0, 0);
}

void rotateSearchSlowly() {
  // Quay tai cho: 2 banh nguoc chieu
  setMotorSpeed(-searchSpeed, searchSpeed);
}

// ======================================================
// DEBUG PRINT
// ======================================================

void printControlDebug(int baseSpeed, float turnOutput, int leftSpeed, int rightSpeed) {
  if (millis() - lastDebugPrintTime < DEBUG_PRINT_INTERVAL_MS) {
    return;
  }

  lastDebugPrintTime = millis();

  float errorX = centerX - (float)cx;

  Serial.println("----- CONTROL DEBUG -----");
  Serial.print("state: ");
  Serial.println(stateToString(currentState));

  Serial.print("id: ");
  Serial.println(markerId);

  Serial.print("cx: ");
  Serial.println(cx);

  Serial.print("area: ");
  Serial.println(area);

  Serial.print("errorX: ");
  Serial.println(errorX);

  Serial.print("Kp: ");
  Serial.println(Kp);

  Serial.print("Kd: ");
  Serial.println(Kd);

  Serial.print("baseSpeed: ");
  Serial.println(baseSpeed);

  Serial.print("turnOutput: ");
  Serial.println(turnOutput);

  Serial.print("leftSpeed: ");
  Serial.println(leftSpeed);

  Serial.print("rightSpeed: ");
  Serial.println(rightSpeed);

  Serial.print("SAFE_MODE_NO_MOTOR: ");
  Serial.println(SAFE_MODE_NO_MOTOR ? "true" : "false");

  Serial.println("-------------------------");
}

// ======================================================
// WEB UI
// ======================================================

void handleRoot() {
  server.send(200, "text/html", makeHtmlPage());
}

void handleSetParams() {
  if (server.hasArg("kp")) Kp = server.arg("kp").toFloat();
  if (server.hasArg("kd")) Kd = server.arg("kd").toFloat();

  if (server.hasArg("centerx")) centerX = server.arg("centerx").toFloat();
  if (server.hasArg("deadzone")) cxDeadzone = server.arg("deadzone").toFloat();

  if (server.hasArg("areafar")) AREA_FAR = server.arg("areafar").toInt();
  if (server.hasArg("areanear")) AREA_NEAR = server.arg("areanear").toInt();

  if (server.hasArg("forward")) baseForwardSpeed = server.arg("forward").toInt();
  if (server.hasArg("backward")) baseBackwardSpeed = server.arg("backward").toInt();
  if (server.hasArg("search")) searchSpeed = server.arg("search").toInt();

  if (server.hasArg("maxturn")) maxTurnOutput = server.arg("maxturn").toFloat();
  if (server.hasArg("pwmlimit")) PWM_LIMIT = server.arg("pwmlimit").toInt();

  if (server.hasArg("turnsign")) TURN_SIGN = server.arg("turnsign").toInt();

  if (server.hasArg("safemode")) {
    int sm = server.arg("safemode").toInt();
    SAFE_MODE_NO_MOTOR = (sm == 1);
  }

  // Reset PID memory sau khi doi he so
  lastErrorX = 0.0;
  lastPidTime = millis();

  server.sendHeader("Location", "/");
  server.send(303);
}

void handleStatus() {
  String text = "";

  text += "state: " + stateToString(currentState) + "\n";
  text += "id: " + String(markerId) + "\n";
  text += "cx: " + String(cx) + "\n";
  text += "area: " + String(area) + "\n";
  text += "errorX: " + String(centerX - (float)cx) + "\n";
  text += "\n";

  text += "Kp: " + String(Kp) + "\n";
  text += "Kd: " + String(Kd) + "\n";
  text += "centerX: " + String(centerX) + "\n";
  text += "cxDeadzone: " + String(cxDeadzone) + "\n";
  text += "AREA_FAR: " + String(AREA_FAR) + "\n";
  text += "AREA_NEAR: " + String(AREA_NEAR) + "\n";
  text += "\n";

  text += "baseForwardSpeed: " + String(baseForwardSpeed) + "\n";
  text += "baseBackwardSpeed: " + String(baseBackwardSpeed) + "\n";
  text += "searchSpeed: " + String(searchSpeed) + "\n";
  text += "PWM_LIMIT: " + String(PWM_LIMIT) + "\n";
  text += "TURN_SIGN: " + String(TURN_SIGN) + "\n";
  text += "\n";

  text += "leftSpeed: " + String(currentLeftSpeed) + "\n";
  text += "rightSpeed: " + String(currentRightSpeed) + "\n";
  text += "last UDP age ms: " + String(millis() - lastUdpTime) + "\n";
  text += "SAFE_MODE_NO_MOTOR: " + String(SAFE_MODE_NO_MOTOR ? "true" : "false") + "\n";

  server.send(200, "text/plain", text);
}

String makeHtmlPage() {
  String html = "";

  html += "<!DOCTYPE html><html><head>";
  html += "<meta charset='UTF-8'>";
  html += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
  html += "<title>ESP32 Robot PID Tuning</title>";

  html += "<style>";
  html += "body{font-family:Arial;background:#f2f2f2;margin:16px;}";
  html += ".box{background:white;padding:14px;margin-bottom:14px;border-radius:10px;box-shadow:0 2px 8px #ccc;}";
  html += "label{display:block;margin-top:10px;font-weight:bold;}";
  html += "input,select{width:100%;padding:8px;font-size:16px;box-sizing:border-box;}";
  html += "button{width:100%;padding:12px;margin-top:16px;font-size:18px;font-weight:bold;}";
  html += ".status{background:#111;color:#0f0;padding:12px;border-radius:8px;font-family:monospace;white-space:pre-wrap;}";
  html += ".warn{color:#b00020;font-weight:bold;}";
  html += "</style>";

  html += "</head><body>";

  html += "<h2>ESP32 Robot PID(cx) Tuning</h2>";

  html += "<div class='box'>";
  html += "<p class='warn'>Luu y: GPIO chi sua trong code Arduino IDE o vung USER CONFIG. Web chi dung de sua PID va toc do.</p>";
  html += "<p>Dia chi: http://192.168.4.1</p>";
  html += "</div>";

  html += "<div class='box'>";
  html += "<form action='/set' method='GET'>";

  html += "<label>SAFE MODE - 1: khong quay motor, 0: cho phep motor</label>";
  html += "<input name='safemode' type='number' step='1' value='" + String(SAFE_MODE_NO_MOTOR ? 1 : 0) + "'>";

  html += "<label>Kp</label>";
  html += "<input name='kp' type='number' step='0.01' value='" + String(Kp) + "'>";

  html += "<label>Kd</label>";
  html += "<input name='kd' type='number' step='0.01' value='" + String(Kd) + "'>";

  html += "<label>CenterX</label>";
  html += "<input name='centerx' type='number' step='1' value='" + String(centerX) + "'>";

  html += "<label>cx Deadzone</label>";
  html += "<input name='deadzone' type='number' step='1' value='" + String(cxDeadzone) + "'>";

  html += "<label>AREA_FAR - marker xa, xe tien</label>";
  html += "<input name='areafar' type='number' step='1' value='" + String(AREA_FAR) + "'>";

  html += "<label>AREA_NEAR - marker qua gan, xe lui/dung</label>";
  html += "<input name='areanear' type='number' step='1' value='" + String(AREA_NEAR) + "'>";

  html += "<label>Base Forward Speed</label>";
  html += "<input name='forward' type='number' step='1' value='" + String(baseForwardSpeed) + "'>";

  html += "<label>Base Backward Speed</label>";
  html += "<input name='backward' type='number' step='1' value='" + String(baseBackwardSpeed) + "'>";

  html += "<label>Search Speed</label>";
  html += "<input name='search' type='number' step='1' value='" + String(searchSpeed) + "'>";

  html += "<label>Max Turn Output</label>";
  html += "<input name='maxturn' type='number' step='1' value='" + String(maxTurnOutput) + "'>";

  html += "<label>PWM LIMIT</label>";
  html += "<input name='pwmlimit' type='number' step='1' value='" + String(PWM_LIMIT) + "'>";

  html += "<label>TURN_SIGN - doi 1 thanh -1 neu xe quay sai huong</label>";
  html += "<input name='turnsign' type='number' step='1' value='" + String(TURN_SIGN) + "'>";

  html += "<button type='submit'>Update Parameters</button>";
  html += "</form>";
  html += "</div>";

  html += "<div class='box'>";
  html += "<h3>Live Status</h3>";
  html += "<div id='status' class='status'>Loading...</div>";
  html += "</div>";

  html += "<script>";
  html += "setInterval(function(){";
  html += "fetch('/status').then(r=>r.text()).then(t=>document.getElementById('status').innerText=t);";
  html += "},500);";
  html += "</script>";

  html += "</body></html>";

  return html;
}
