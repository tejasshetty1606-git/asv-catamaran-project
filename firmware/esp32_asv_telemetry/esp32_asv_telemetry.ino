#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

// ==========================================
// 1. WI-FI & SERVER CONFIGURATION
// ==========================================
const char* WIFI_SSID     = "YOUR_PHONE_HOTSPOT_NAME";
const char* WIFI_PASSWORD = "YOUR_PHONE_HOTSPOT_PASSWORD";
const char* SERVER_BASE   = "https://asv.nivixsa.com";

const unsigned long SYNC_INTERVAL_MS = 1000;
const int HTTP_TIMEOUT_MS = 5000;

// ==========================================
// 2. PIN MAPPING (L298N #1 & #2)
// ==========================================
// L298N #1 — Propulsion (Left & Right)
const int L_EN  = 25;
const int L_IN1 = 26;
const int L_IN2 = 27;
const int R_EN  = 14;
const int R_IN3 = 32;
const int R_IN4 = 33;

// L298N #2 — Conveyor (BO Motors)
const int C_EN  = 18;
const int C_IN1 = 19;
const int C_IN2 = 23;

// ==========================================
// 3. LIVE STATE
// ==========================================
int currentLeftPwm = 0;
int currentRightPwm = 0;
String currentConveyor = "STOP";
String nextStatusMsg = "Ready";
unsigned long lastSyncMs = 0;

void setPropulsion(int leftPwm, int rightPwm) {
  leftPwm = constrain(leftPwm, -255, 255);
  rightPwm = constrain(rightPwm, -255, 255);

  digitalWrite(L_IN1, leftPwm > 0 ? HIGH : LOW);
  digitalWrite(L_IN2, leftPwm < 0 ? HIGH : LOW);
  analogWrite(L_EN, abs(leftPwm));

  digitalWrite(R_IN3, rightPwm > 0 ? HIGH : LOW);
  digitalWrite(R_IN4, rightPwm < 0 ? HIGH : LOW);
  analogWrite(R_EN, abs(rightPwm));

  currentLeftPwm = leftPwm;
  currentRightPwm = rightPwm;
}

void setConveyor(const String& cmd) {
  if (cmd == "COLLECT") {
    digitalWrite(C_IN1, HIGH);
    digitalWrite(C_IN2, LOW);
    analogWrite(C_EN, 200);
    currentConveyor = "COLLECT";
  } else if (cmd == "REVERSE") {
    digitalWrite(C_IN1, LOW);
    digitalWrite(C_IN2, HIGH);
    analogWrite(C_EN, 200);
    currentConveyor = "REVERSE";
  } else {
    digitalWrite(C_IN1, LOW);
    digitalWrite(C_IN2, LOW);
    analogWrite(C_EN, 0);
    currentConveyor = "STOP";
  }
}

void stopAllMotors() {
  setPropulsion(0, 0);
  setConveyor("STOP");
}

void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("[WiFi] Connecting");
  while (WiFi.status() != WL_CONNECTED) {
    stopAllMotors();
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("[WiFi] Connected, IP: ");
  Serial.println(WiFi.localIP());
}

void setup() {
  Serial.begin(115200);

  pinMode(L_EN, OUTPUT);
  pinMode(L_IN1, OUTPUT);
  pinMode(L_IN2, OUTPUT);
  pinMode(R_EN, OUTPUT);
  pinMode(R_IN3, OUTPUT);
  pinMode(R_IN4, OUTPUT);

  pinMode(C_EN, OUTPUT);
  pinMode(C_IN1, OUTPUT);
  pinMode(C_IN2, OUTPUT);

  stopAllMotors();
  connectWiFi();
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    stopAllMotors();
    connectWiFi();
    return;
  }

  if (millis() - lastSyncMs < SYNC_INTERVAL_MS) {
    return;
  }
  lastSyncMs = millis();

  WiFiClientSecure client;
  client.setInsecure();

  HTTPClient http;
  String url = String(SERVER_BASE) + "/api/esp32";
  if (!http.begin(client, url)) {
    Serial.println("[HTTP] begin() failed");
    return;
  }
  http.setTimeout(HTTP_TIMEOUT_MS);
  http.addHeader("Content-Type", "application/json");

  JsonDocument outDoc;
  outDoc["actual_left_pwm"] = currentLeftPwm;
  outDoc["actual_right_pwm"] = currentRightPwm;
  outDoc["conveyor_state"] = currentConveyor;
  outDoc["status_msg"] = nextStatusMsg;

  String body;
  serializeJson(outDoc, body);

  int code = http.POST(body);
  if (code == 200) {
    String resp = http.getString();
    JsonDocument inDoc;
    DeserializationError err = deserializeJson(inDoc, resp);
    if (!err) {
      bool estop = inDoc["estop"] | false;
      int leftPwm = inDoc["left_pwm"] | 0;
      int rightPwm = inDoc["right_pwm"] | 0;
      String convCmd = inDoc["conveyor_cmd"] | "STOP";
      bool wasteAlert = inDoc["waste_alert"] | false;
      String detClass = inDoc["detected_class"] | "None";

      if (estop) {
        stopAllMotors();
        nextStatusMsg = "ESTOP Active";
      } else {
        setPropulsion(leftPwm, rightPwm);
        setConveyor(convCmd);
        if (wasteAlert) {
          Serial.printf("[ALERT] Waste detected: %s\n", detClass.c_str());
          nextStatusMsg = "Waste alert received: " + detClass;
        } else {
          nextStatusMsg = "OK";
        }
      }
    }
  } else {
    Serial.printf("[HTTP] POST failed, code=%d\n", code);
  }
  http.end();
}
