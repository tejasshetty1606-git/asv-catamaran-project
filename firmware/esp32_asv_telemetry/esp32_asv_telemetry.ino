/************************************************************
  PROJECT: ASV BOAT CONTROL SYSTEM
  CONTROLLER: ESP32 DEVKIT
  DASHBOARD: https://asv12.nivixsa.com

  FEATURES:
  1. Wi-Fi connection
  2. Dashboard command reception
  3. Two propulsion motors (L298N Driver 1)
  4. Two independent conveyor motors (L298N Driver 2)
  5. Telemetry transmission
  6. Emergency stop
  7. Communication timeout protection

  FIXED GPIO CONFIGURATION:
  PROPULSION: 25, 26, 27, 14, 32, 33
  CONVEYOR:   16, 17, 18, 19, 21, 22
************************************************************/

#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
#include <esp_arduino_version.h>

// ==========================================================
// 1. WIFI CONFIGURATION
// ==========================================================

const char* WIFI_SSID = "unknown 16";
const char* WIFI_PASSWORD = "12345678";

// ==========================================================
// 2. SERVER CONFIGURATION
// ==========================================================

const char* SERVER_BASE = "https://asv12.nivixsa.com";

const char* COMMAND_URL =
  "https://asv12.nivixsa.com/api/commands";

const char* TELEMETRY_URL =
  "https://asv12.nivixsa.com/api/esp32";

// ==========================================================
// 3. TIMING CONFIGURATION
// ==========================================================

const unsigned long COMMAND_INTERVAL = 250;
const unsigned long TELEMETRY_INTERVAL = 1000;
const unsigned long COMMAND_TIMEOUT = 1500;
const unsigned long WIFI_RETRY_INTERVAL = 5000;

// ==========================================================
// 4. PROPULSION MOTOR PINS - L298N DRIVER 1
// ==========================================================

// LEFT PROPULSION MOTOR

#define LEFT_EN   25
#define LEFT_IN1  26
#define LEFT_IN2  27

// RIGHT PROPULSION MOTOR

#define RIGHT_EN  14
#define RIGHT_IN1 32
#define RIGHT_IN2 33

// ==========================================================
// 5. CONVEYOR MOTOR PINS - L298N DRIVER 2
// ==========================================================

// CONVEYOR MOTOR 1

#define CONV1_EN   16
#define CONV1_IN1  17
#define CONV1_IN2  18

// CONVEYOR MOTOR 2

#define CONV2_EN   19
#define CONV2_IN1  21
#define CONV2_IN2  22

// ==========================================================
// 6. PWM CONFIGURATION
// ==========================================================

#define PWM_FREQUENCY 1000
#define PWM_RESOLUTION 8

// Separate PWM channels for Arduino-ESP32 core 2.x


#define CH_LEFT 0
#define CH_RIGHT 1
#define CH_CONV1 2
#define CH_CONV2 3


// ==========================================================
// 7. GLOBAL VARIABLES
// ==========================================================

String currentMode = "STOP";

int leftMotorSpeed = 0;
int rightMotorSpeed = 0;

int conveyor1Speed = 0;
int conveyor2Speed = 0;

bool conveyor1State = false;
bool conveyor2State = false;

bool emergencyStop = false;
bool commandReceived = false;

unsigned long lastCommandTime = 0;
unsigned long lastCommandPoll = 0;
unsigned long lastTelemetry = 0;
unsigned long lastWiFiAttempt = 0;

// ==========================================================
// 8. PWM INITIALIZATION
// ==========================================================

void initializePWM() {

#if ESP_ARDUINO_VERSION_MAJOR >= 3

  if (!ledcAttach(LEFT_EN, PWM_FREQUENCY, PWM_RESOLUTION))
    Serial.println("LEFT PWM initialization failed");

  if (!ledcAttach(RIGHT_EN, PWM_FREQUENCY, PWM_RESOLUTION))
    Serial.println("RIGHT PWM initialization failed");

  if (!ledcAttach(CONV1_EN, PWM_FREQUENCY, PWM_RESOLUTION))
    Serial.println("CONVEYOR 1 PWM initialization failed");

  if (!ledcAttach(CONV2_EN, PWM_FREQUENCY, PWM_RESOLUTION))
    Serial.println("CONVEYOR 2 PWM initialization failed");

#else

  ledcSetup(CH_LEFT, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcSetup(CH_RIGHT, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcSetup(CH_CONV1, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcSetup(CH_CONV2, PWM_FREQUENCY, PWM_RESOLUTION);

  ledcAttachPin(LEFT_EN, CH_LEFT);
  ledcAttachPin(RIGHT_EN, CH_RIGHT);
  ledcAttachPin(CONV1_EN, CH_CONV1);
  ledcAttachPin(CONV2_EN, CH_CONV2);

#endif
}

// ==========================================================
// 9. PWM OUTPUT FUNCTION
// ==========================================================

void writeMotorPWM(int pin, int speed, int channel) {

  speed = constrain(abs(speed), 0, 255);

#if ESP_ARDUINO_VERSION_MAJOR >= 3

  ledcWrite(pin, speed);

#else

  ledcWrite(channel, speed);

#endif
}

// ==========================================================
// 10. MOTOR CONTROL FUNCTION
// ==========================================================

void setMotor(
  int pwmPin,
  int in1,
  int in2,
  int speed,
  int channel
) {

  speed = constrain(speed, -255, 255);

  if (speed > 0) {

    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);

  }

  else if (speed < 0) {

    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);

  }

  else {

    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);

  }

  writeMotorPWM(pwmPin, speed, channel);
}

// ==========================================================
// 11. BOAT PROPULSION CONTROL
// ==========================================================

void controlBoat(int leftSpeed, int rightSpeed) {

  if (emergencyStop) return;

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  setMotor(
    LEFT_EN,
    LEFT_IN1,
    LEFT_IN2,
    leftSpeed,
    CH_LEFT
  );

  setMotor(
    RIGHT_EN,
    RIGHT_IN1,
    RIGHT_IN2,
    rightSpeed,
    CH_RIGHT
  );

  leftMotorSpeed = leftSpeed;
  rightMotorSpeed = rightSpeed;
}

// ==========================================================
// 12. INDEPENDENT CONVEYOR CONTROL
// ==========================================================

void controlConveyor(bool motor1, bool motor2) {

  if (emergencyStop) return;

  conveyor1State = motor1;
  conveyor2State = motor2;

  conveyor1Speed = motor1 ? 255 : 0;
  conveyor2Speed = motor2 ? 255 : 0;

  setMotor(
    CONV1_EN,
    CONV1_IN1,
    CONV1_IN2,
    conveyor1Speed,
    CH_CONV1
  );

  setMotor(
    CONV2_EN,
    CONV2_IN1,
    CONV2_IN2,
    conveyor2Speed,
    CH_CONV2
  );
}

// ==========================================================
// 13. STOP ALL MOTORS
// ==========================================================

void stopAllMotors() {

  setMotor(
    LEFT_EN, LEFT_IN1, LEFT_IN2, 0, CH_LEFT
  );

  setMotor(
    RIGHT_EN, RIGHT_IN1, RIGHT_IN2, 0, CH_RIGHT
  );

  setMotor(
    CONV1_EN, CONV1_IN1, CONV1_IN2, 0, CH_CONV1
  );

  setMotor(
    CONV2_EN, CONV2_IN1, CONV2_IN2, 0, CH_CONV2
  );

  leftMotorSpeed = 0;
  rightMotorSpeed = 0;

  conveyor1Speed = 0;
  conveyor2Speed = 0;

  conveyor1State = false;
  conveyor2State = false;
}

// ==========================================================
// 14. WIFI CONNECTION
// ==========================================================

void connectWiFi() {

  Serial.println();
  Serial.println("Connecting to WiFi...");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long startTime = millis();

  while (
    WiFi.status() != WL_CONNECTED &&
    millis() - startTime < 15000
  ) {

    delay(500);
    Serial.print(".");

  }

  if (WiFi.status() == WL_CONNECTED) {

    Serial.println();
    Serial.println("WiFi Connected!");

    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());

  }

  else {

    Serial.println();
    Serial.println("WiFi connection failed");

    stopAllMotors();

  }
}

// ==========================================================
// 15. RECEIVE DASHBOARD COMMANDS
// ==========================================================

void receiveDashboardCommands() {

  if (WiFi.status() != WL_CONNECTED) return;

  WiFiClientSecure client;

  // Suitable for initial testing.
  // Replace with CA certificate validation for deployment.
  client.setInsecure();

  HTTPClient http;

  http.setTimeout(1500);

  if (!http.begin(client, COMMAND_URL)) {

    Serial.println("Command HTTP initialization failed");
    return;

  }

  int httpCode = http.GET();

  if (httpCode == HTTP_CODE_OK) {

    String response = http.getString();

    Serial.println();
    Serial.println("Dashboard command:");
    Serial.println(response);

    DynamicJsonDocument doc(2048);

    DeserializationError error =
      deserializeJson(doc, response);

    if (error) {

      Serial.print("JSON Error: ");
      Serial.println(error.c_str());

      http.end();
      return;

    }

    // Expected flat JSON object:
    // {
    //   "mode":"MANUAL",
    //   "left_pwm":180,
    //   "right_pwm":180,
    //   "conveyor_1":true,
    //   "conveyor_2":true,
    //   "scoop_trigger":false,
    //   "estop":false
    // }

    String mode = doc["mode"] | "STOP";

    mode.toUpperCase();

    // Emergency stop command

    bool estop = doc["estop"] | false;

    if (mode == "ESTOP" || estop) {

      emergencyStop = true;
      currentMode = "ESTOP";

      stopAllMotors();

      commandReceived = true;
      lastCommandTime = millis();

      Serial.println("EMERGENCY STOP ACTIVATED");

      http.end();
      return;

    }

    // RESET command clears the emergency-stop latch.
    // Motors remain stopped until a new movement command.

    if (mode == "RESET") {

      emergencyStop = false;
      currentMode = "STOP";

      stopAllMotors();

      commandReceived = true;
      lastCommandTime = millis();

      Serial.println("Emergency stop reset");

      http.end();
      return;

    }

    if (emergencyStop) {

      stopAllMotors();

      http.end();
      return;

    }

    // Accept MANUAL and AUTO commands.
    // Both use signed PWM values.

    if (mode == "MANUAL" || mode == "AUTO") {

      int left = doc["left_pwm"] | 0;
      int right = doc["right_pwm"] | 0;

      left = constrain(left, -255, 255);
      right = constrain(right, -255, 255);

      controlBoat(left, right);

      // Independent conveyor commands.
      // If the explicit conveyor fields are absent,
      // use the older scoop_trigger field for both motors.

      bool conveyor1;
      bool conveyor2;

      if (
        doc["conveyor_1"].is<bool>() ||
        doc["conveyor_2"].is<bool>()
      ) {

        conveyor1 = doc["conveyor_1"] | false;
        conveyor2 = doc["conveyor_2"] | false;

      }

      else {

        bool scoop = doc["scoop_trigger"] | false;

        conveyor1 = scoop;
        conveyor2 = scoop;

      }

      controlConveyor(conveyor1, conveyor2);

      currentMode = mode;

      commandReceived = true;
      lastCommandTime = millis();

      Serial.println("Command executed");

    }

    else if (mode == "STOP") {

      stopAllMotors();

      currentMode = "STOP";

      commandReceived = true;
      lastCommandTime = millis();

    }

    else {

      Serial.println("Invalid mode received");

    }

  }

  else {

    Serial.print("Command HTTP error: ");
    Serial.println(httpCode);

  }

  http.end();
}

// ==========================================================
// 16. SEND TELEMETRY TO DASHBOARD
// ==========================================================

void sendTelemetry() {

  if (WiFi.status() != WL_CONNECTED) return;

  WiFiClientSecure client;

  client.setInsecure();

  HTTPClient http;

  http.setTimeout(1500);

  if (!http.begin(client, TELEMETRY_URL)) {

    Serial.println("Telemetry HTTP initialization failed");
    return;

  }

  http.addHeader(
    "Content-Type",
    "application/json"
  );

  DynamicJsonDocument doc(1024);

  // Preserve existing backend telemetry fields.

  doc["left_pwm"] = leftMotorSpeed;
  doc["right_pwm"] = rightMotorSpeed;

  doc["mode"] = currentMode;

  doc["scoop_trigger"] =
    conveyor1State || conveyor2State;

  doc["dist_left_cm"] = -1;
  doc["dist_right_cm"] = -1;

  doc["emergency_stop"] = emergencyStop;

  doc["wifi_connected"] =
    WiFi.status() == WL_CONNECTED;

  doc["command_received"] = commandReceived;

  // Additional conveyor telemetry

  doc["conveyor_1"] = conveyor1State;
  doc["conveyor_2"] = conveyor2State;

  doc["conveyor_1_pwm"] = conveyor1Speed;
  doc["conveyor_2_pwm"] = conveyor2Speed;

  // Connection diagnostics

  doc["wifi_rssi"] = WiFi.RSSI();

  doc["ip_address"] = WiFi.localIP().toString();

  doc["uptime_ms"] = millis();

  String jsonData;

  serializeJson(doc, jsonData);

  Serial.println();
  Serial.println("Sending telemetry:");
  Serial.println(jsonData);

  int httpCode = http.POST(jsonData);

  if (httpCode > 0) {

    Serial.print("Telemetry HTTP response: ");
    Serial.println(httpCode);

  }

  else {

    Serial.print("Telemetry error: ");
    Serial.println(http.errorToString(httpCode));

  }

  http.end();
}

// ==========================================================
// 17. COMMUNICATION FAILSAFE
// ==========================================================

void checkCommandTimeout() {

  if (
    commandReceived &&
    millis() - lastCommandTime > COMMAND_TIMEOUT
  ) {

    Serial.println("COMMAND TIMEOUT!");

    stopAllMotors();

    currentMode = "STOP";

    commandReceived = false;

  }

}

// ==========================================================
// 18. SETUP
// ==========================================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("=================================");
  Serial.println(" ASV BOAT CONTROL SYSTEM");
  Serial.println(" ESP32 INITIALIZATION");
  Serial.println("=================================");

  // Configure motor direction pins.

  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);

  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);

  pinMode(CONV1_IN1, OUTPUT);
  pinMode(CONV1_IN2, OUTPUT);

  pinMode(CONV2_IN1, OUTPUT);
  pinMode(CONV2_IN2, OUTPUT);

  // Initialize PWM.

  initializePWM();

  // Motors OFF during startup.

  stopAllMotors();

  // Connect to WiFi.

  connectWiFi();

  lastCommandTime = millis();

  Serial.println();
  Serial.println("ESP32 READY");
  Serial.println("Waiting for dashboard commands...");

}

// ==========================================================
// 19. MAIN LOOP
// ==========================================================

void loop() {

  unsigned long now = millis();

  // WiFi reconnection

  if (WiFi.status() != WL_CONNECTED) {

    stopAllMotors();

    if (
      now - lastWiFiAttempt >= WIFI_RETRY_INTERVAL
    ) {

      lastWiFiAttempt = now;

      Serial.println("Reconnecting WiFi...");

      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    }

  }

  // Receive dashboard commands every 250 ms.

  if (
    WiFi.status() == WL_CONNECTED &&
    now - lastCommandPoll >= COMMAND_INTERVAL
  ) {

    lastCommandPoll = now;

    receiveDashboardCommands();

  }

  // Send telemetry every 1 second.

  if (
    WiFi.status() == WL_CONNECTED &&
    now - lastTelemetry >= TELEMETRY_INTERVAL
  ) {

    lastTelemetry = now;

    sendTelemetry();

  }

  // Check command timeout.

  checkCommandTimeout();

  delay(5);

}