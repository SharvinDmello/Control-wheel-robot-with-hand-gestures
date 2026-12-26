/*
 * L298N Hardware Isolation Motor Test for ESP32
 * Pin Configuration (channel A = right side, channel B = left side):
 * - ENA: GPIO 25 (Right Motor Enable)
 * - IN1: GPIO 26 (Right Motor IN1)
 * - IN2: GPIO 27 (Right Motor IN2)
 * - IN3: GPIO 14 (Left Motor IN3)
 * - IN4: GPIO 12 (Left Motor IN4)
 * - ENB: GPIO 13 (Left Motor Enable)
 */

const int ENA = 25;
const int IN1 = 26;
const int IN2 = 27;
const int IN3 = 14;
const int IN4 = 12;
const int ENB = 13;

void stopAll() {
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n--- Starting L298N Motor Test (6 Pins Connected) ---");

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
  stopAll();
}

void loop() {
  // Test 1: Right Motors Only
  Serial.println("[TEST 1] Testing RIGHT Motors (ENA=25, IN1=26, IN2=27)...");
  analogWrite(ENA, 200);
  digitalWrite(ENB, LOW);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  delay(2000);
  stopAll();
  delay(1000);

  // Test 2: Left Motors Only
  Serial.println("[TEST 2] Testing LEFT Motors (ENB=13, IN3=14, IN4=12)...");
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, HIGH);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  delay(2000);
  stopAll();
  delay(1000);

  // Test 3: Both Motors Forward
  Serial.println("[TEST 3] Testing ALL Motors FORWARD...");
  analogWrite(ENA, 200);
  digitalWrite(ENB, HIGH);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  delay(2000);
  stopAll();
  delay(2000);
}
