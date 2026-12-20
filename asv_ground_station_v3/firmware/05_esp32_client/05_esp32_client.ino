#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

// WiFi & Ground Station Configuration
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
const char* SERVER_URL = "http://192.168.1.100:8000/api/esp32";

// Motor Pins (L298N / Dual H-Bridge)
const int LEFT_IN1 = 25;
const int LEFT_IN2 = 26;
const int RIGHT_IN1 = 27;
const int RIGHT_IN2 = 14;

// Ultrasonic Pins
const int TRIG_L = 12;
const int ECHO_L = 13;
const int TRIG_R = 32;
const int ECHO_R = 33;

// Scoop Relay / Servo Pin
const int SCOOP_PIN = 4;

// Analog Sensor Pins
const int VOLT_PIN = 34;
const int CURR_PIN = 35;

unsigned long lastPostMs = 0;
const unsigned long POST_INTERVAL_MS = 500;

float readUltrasonicCm(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long duration = pulseIn(echoPin, HIGH, 25000);
  if (duration == 0) return 250.0;
  return (duration * 0.0343) / 2.0;
}

void setMotors(bool l1, bool l2, bool r1, bool r2) {
  digitalWrite(LEFT_IN1, l1);
  digitalWrite(LEFT_IN2, l2);
  digitalWrite(RIGHT_IN1, r1);
  digitalWrite(RIGHT_IN2, r2);
}

void applyManualCommand(const String& cmd) {
  if (cmd == "FORWARD") {
    setMotors(HIGH, LOW, HIGH, LOW);
  } else if (cmd == "BACKWARD") {
    setMotors(LOW, HIGH, LOW, HIGH);
  } else if (cmd == "LEFT") {
    setMotors(LOW, HIGH, HIGH, LOW);
  } else if (cmd == "RIGHT") {
    setMotors(HIGH, LOW, LOW, HIGH);
  } else {
    setMotors(LOW, LOW, LOW, LOW);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);
  pinMode(SCOOP_PIN, OUTPUT);
  pinMode(TRIG_L, OUTPUT);
  pinMode(ECHO_L, INPUT);
  pinMode(TRIG_R, OUTPUT);
  pinMode(ECHO_R, INPUT);

  setMotors(LOW, LOW, LOW, LOW);
  digitalWrite(SCOOP_PIN, LOW);

  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected.");
}

void loop() {
  if (millis() - lastPostMs < POST_INTERVAL_MS) return;
  lastPostMs = millis();

  if (WiFi.status() != WL_CONNECTED) return;

  float distL = readUltrasonicCm(TRIG_L, ECHO_L);
  float distR = readUltrasonicCm(TRIG_R, ECHO_R);
  float voltage = (analogRead(VOLT_PIN) / 4095.0) * 15.0;
  float current = (analogRead(CURR_PIN) / 4095.0) * 10.0;

  StaticJsonDocument<256> doc;
  doc["voltage"] = voltage;
  doc["current"] = current;
  doc["dist_left_cm"] = distL;
  doc["dist_right_cm"] = distR;
  doc["scoop_status"] = "IDLE";

  String body;
  serializeJson(doc, body);

  HTTPClient http;
  http.begin(SERVER_URL);
  http.addHeader("Content-Type", "application/json");
  int code = http.POST(body);

  if (code == 200) {
    String resp = http.getString();
    StaticJsonDocument<512> respDoc;
    if (deserializeJson(respDoc, resp) == DeserializationError::Ok) {
      String mode = respDoc["control_mode"] | "AUTO";
      String manualCmd = respDoc["manual_cmd"] | "STOP";
      bool scoopTrigger = respDoc["scoop_trigger"] | false;

      if (scoopTrigger) {
        digitalWrite(SCOOP_PIN, HIGH);
        delay(400);
        digitalWrite(SCOOP_PIN, LOW);
      }

      if (mode == "MANUAL") {
        applyManualCommand(manualCmd);
      } else {
        // AUTO mode: simple obstacle-aware forward drive
        if (distL < 60.0 || distR < 60.0) {
          setMotors(HIGH, LOW, LOW, HIGH);
        } else {
          setMotors(HIGH, LOW, HIGH, LOW);
        }
      }
    }
  }
  http.end();
}
