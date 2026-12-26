/*
 * Stage 4: ESP32 Wi-Fi Gesture Controlled Robot Car with L298N Motor Driver
 * Fixes Applied:
 * 1. ELIMINATED PWM BEEPING SOUND: Replaced analogWrite with full 100% digital HIGH.
 *    (Low PWM was dropping voltage to ~0.2V, causing coil vibration whine and stalling).
 * 2. FIXED STEERING DIRECTION:
 *    - Tilt Left  -> Channel A Forward + Channel B Backward (Car spins LEFT)
 *    - Tilt Right -> Channel B Forward + Channel A Backward (Car spins RIGHT)
 * 3. ALL 4 WHEELS ACTIVE: Full 100% torque delivered to all 4 wheels.
 *
 * Pin Configuration:
 * - ENA: GPIO 25 (Motor Enable A)
 * - IN1: GPIO 26 (Motor Dir 1A)
 * - IN2: GPIO 27 (Motor Dir 2A)
 * - IN3: GPIO 14 (Motor Dir 1B)
 * - IN4: GPIO 12 (Motor Dir 2B)
 * - ENB: GPIO 13 (Motor Enable B)
 * - TRIG: GPIO 18 (HC-SR04 Trigger)
 * - ECHO: GPIO 19 (HC-SR04 Echo via voltage divider)
 */

#include <WiFi.h>
#include <WiFiUdp.h>

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Copy secrets.example.h to secrets.h in this sketch folder and set your Wi-Fi password."
#endif

// Wi-Fi Access Point Configuration
const char* AP_SSID = "RobotCar_AP";
const char* AP_PASS = SECRET_AP_PASS;
const unsigned int UDP_PORT = 4210;

WiFiUDP udp;
char packetBuffer[255];

// L298N Motor Driver Pin Definitions
const int ENA = 25;  // Motor Enable A
const int IN1 = 26;  // Motor IN1
const int IN2 = 27;  // Motor IN2
const int IN3 = 14;  // Motor IN3
const int IN4 = 12;  // Motor IN4
const int ENB = 13;  // Motor Enable B

// Ultrasonic Sensor Pins
const int TRIG_PIN = 18;
const int ECHO_PIN = 19;
const unsigned long TIMEOUT_US = 25000UL;
const float OBSTACLE_STOP_DISTANCE_CM = 20.0f;
const float OUT_OF_RANGE_CM = 999.0f;
const unsigned long SONAR_INTERVAL_MS = 60;
const unsigned long ECHO_START_TIMEOUT_US = 5000UL;
const int CLEAR_READINGS_TO_RELEASE = 3;
const int ECHO_BUSY_LIMIT = 5;  // About 300 ms

// State Variables
unsigned long lastPacketTime = 0;
const unsigned long WATCHDOG_TIMEOUT_MS = 500;
String currentCommand = "STOP";
bool isFailsafeActive = true;
float currentDistanceCm = OUT_OF_RANGE_CM;
unsigned long lastSonarTime = 0;
int clearReadings = 0;
int echoBusyCount = 0;
bool sonarFault = false;
bool forwardBlocked = true;  // Blocked until the sensor proves the path is clear
bool wasBraking = false;

// Motor Primitive Functions
void stopMotors() {
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void moveForward() {
  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);
  // Channel A Forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  // Channel B Forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void moveBackward() {
  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);
  // Channel A Backward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  // Channel B Backward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

// FULL POWER ACTIVE TURNS (No PWM whine, 100% torque to all 4 wheels)
void rotateLeft() {
  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);
  // Channel A Forward (Pushes right side forward)
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  // Channel B Backward (Pulls left side backward)
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void rotateRight() {
  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);
  // Channel A Backward (Pulls right side backward)
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  // Channel B Forward (Pushes left side forward)
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

// Takes one distance reading and updates the obstacle brake.
// Every healthy HC-SR04 raises ECHO shortly after a trigger, even with nothing in
// range. No rising edge therefore means a sensor fault, not a clear path.
void checkObstacle() {
  if (millis() - lastSonarTime < SONAR_INTERVAL_MS) return;
  lastSonarTime = millis();

  bool pathClear = false;
  sonarFault = false;

  if (digitalRead(ECHO_PIN) == HIGH) {
    // ECHO still high from the last ping (slow no-echo timeout on some modules).
    // A line that stays high is a fault.
    if (++echoBusyCount < ECHO_BUSY_LIMIT) return;
    sonarFault = true;
  } else {
    echoBusyCount = 0;

    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    unsigned long waitStart = micros();
    while (digitalRead(ECHO_PIN) == LOW) {
      if (micros() - waitStart > ECHO_START_TIMEOUT_US) {
        sonarFault = true;
        break;
      }
    }

    if (!sonarFault) {
      unsigned long echoStart = micros();
      unsigned long duration = 0;
      while (digitalRead(ECHO_PIN) == HIGH && duration <= TIMEOUT_US) {
        duration = micros() - echoStart;
      }
      currentDistanceCm = duration > TIMEOUT_US ? OUT_OF_RANGE_CM : (duration * 0.0343f) / 2.0f;
      pathClear = currentDistanceCm > OBSTACLE_STOP_DISTANCE_CM;
    }
  }

  // Brake on the first bad reading, release only after several good ones
  if (pathClear) {
    if (clearReadings < CLEAR_READINGS_TO_RELEASE) clearReadings++;
  } else {
    clearReadings = 0;
  }
  forwardBlocked = clearReadings < CLEAR_READINGS_TO_RELEASE;
}

// Command Execution Engine
void executeCommand(const String& cmd) {
  bool braking = (cmd == "FORWARD" && forwardBlocked);
  if (braking && !wasBraking) {
    if (sonarFault) {
      Serial.println("[OBSTACLE BRAKE] No response from ultrasonic sensor! Forward motion blocked.");
    } else {
      Serial.printf("[OBSTACLE BRAKE] Forward motion blocked (last reading %.1f cm).\n", currentDistanceCm);
    }
  }
  wasBraking = braking;

  if (braking) {
    stopMotors();
  } else if (cmd == "FORWARD") {
    moveForward();
  } else if (cmd == "BACKWARD") {
    moveBackward();
  } else if (cmd == "ROTATE_LEFT") {
    rotateLeft();
  } else if (cmd == "ROTATE_RIGHT") {
    rotateRight();
  } else {
    stopMotors();
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n========================================================");
  Serial.println(" Stage 4: ESP32 Robot Car - Full-Power Active Steering");
  Serial.println("========================================================");

  // Configure Motor Pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
  stopMotors();

  // Configure Ultrasonic Pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT_PULLDOWN);
  digitalWrite(TRIG_PIN, LOW);

  // Start Wi-Fi Access Point
  WiFi.mode(WIFI_AP);
  if (WiFi.softAP(AP_SSID, AP_PASS)) {
    Serial.printf("[INFO] Access Point Started: %s\n", AP_SSID);
    Serial.printf("[INFO] IP Address: %s\n", WiFi.softAPIP().toString().c_str());
  } else {
    Serial.println("[ERROR] Failed to start SoftAP!");
  }

  // Start UDP Listener
  udp.begin(UDP_PORT);
  Serial.printf("[INFO] UDP Listener active on port %d\n", UDP_PORT);
  Serial.println("[INFO] Motors Ready. 100% Power Clean Active Steering.");
  Serial.println("--------------------------------------------------------");
}

void loop() {
  checkObstacle();

  if (udp.parsePacket() > 0) {
    int len = udp.read(packetBuffer, sizeof(packetBuffer) - 1);
    packetBuffer[len > 0 ? len : 0] = '\0';

    currentCommand = String(packetBuffer);
    currentCommand.trim();
    lastPacketTime = millis();
    isFailsafeActive = false;

    // Acknowledge so the laptop can show the real link status
    udp.beginPacket(udp.remoteIP(), udp.remotePort());
    udp.print("ACK");
    udp.endPacket();

    Serial.printf("[CMD] %-12s | Distance: %5.1f cm\n", currentCommand.c_str(), currentDistanceCm);
  }

  if (!isFailsafeActive && (millis() - lastPacketTime > WATCHDOG_TIMEOUT_MS)) {
    isFailsafeActive = true;
    currentCommand = "STOP";
    Serial.println("[WATCHDOG TIMEOUT] Signal lost. Motors stopped!");
  }

  // Re-applied every pass so the obstacle brake does not wait for the next packet
  executeCommand(currentCommand);
}
