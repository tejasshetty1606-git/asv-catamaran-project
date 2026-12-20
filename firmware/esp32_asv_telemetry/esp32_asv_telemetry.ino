// Quick Offline Test — L298N #1 Propulsion Motors (MAX PWM: 255)
const int L_EN = 25, L_IN1 = 26, L_IN2 = 27;
const int R_EN = 14, R_IN3 = 32, R_IN4 = 33;

void setup() {
  Serial.begin(115200);
  pinMode(L_EN, OUTPUT); pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT);
  pinMode(R_EN, OUTPUT); pinMode(R_IN3, OUTPUT); pinMode(R_IN4, OUTPUT);
}

void loop() {
  Serial.println("FORWARD (MAX PWM 255)");
  digitalWrite(L_IN1, HIGH); digitalWrite(L_IN2, LOW); analogWrite(L_EN, 255);
  digitalWrite(R_IN3, HIGH); digitalWrite(R_IN4, LOW); analogWrite(R_EN, 255);
  delay(3000);

  Serial.println("STOP");
  analogWrite(L_EN, 0); analogWrite(R_EN, 0);
  delay(2000);
}