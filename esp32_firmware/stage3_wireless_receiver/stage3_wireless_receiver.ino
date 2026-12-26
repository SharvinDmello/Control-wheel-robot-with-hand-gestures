/*
 * Stage 3: ESP32 Wi-Fi Access Point & UDP Gesture Receiver
 * Vision-Based Hand Gesture Controlled Smart Robot Car
 *
 * Microcontroller: ESP32
 * Wi-Fi Mode: SoftAP (Access Point - no external router needed)
 * Protocol: UDP (Port 4210)
 *
 * Safety Features:
 * - Watchdog Fail-Safe: Automatically stops car if no packet received within 500ms
 * - Serial Monitor feedback at 115200 baud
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
char packetBuffer[255]; // Buffer to hold incoming packet

// Watchdog safety timer
unsigned long lastPacketTime = 0;
const unsigned long WATCHDOG_TIMEOUT_MS = 500;
String currentCommand = "STOP";
bool isTimeout = true;

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n==============================================");
  Serial.println(" Stage 3: ESP32 Wi-Fi AP & UDP Receiver");
  Serial.println("==============================================");

  // Configure ESP32 as an Access Point
  WiFi.mode(WIFI_AP);
  bool apStarted = WiFi.softAP(AP_SSID, AP_PASS);

  if (apStarted) {
    Serial.print("[INFO] Access Point Started: ");
    Serial.println(AP_SSID);
    Serial.print("[INFO] AP IP Address: ");
    Serial.println(WiFi.softAPIP()); // Default: 192.168.4.1
  } else {
    Serial.println("[ERROR] Failed to start SoftAP!");
  }

  // Start UDP listening
  udp.begin(UDP_PORT);
  Serial.printf("[INFO] UDP Listener active on port %d\n", UDP_PORT);
  Serial.println("[INFO] Waiting for gesture commands from laptop...");
  Serial.println("----------------------------------------------");
}

void loop() {
  int packetSize = udp.parsePacket();

  if (packetSize > 0) {
    int len = udp.read(packetBuffer, sizeof(packetBuffer) - 1);
    if (len > 0) {
      packetBuffer[len] = '\0';
    }

    String receivedCmd = String(packetBuffer);
    receivedCmd.trim();

    // Update command and watchdog timer
    currentCommand = receivedCmd;
    lastPacketTime = millis();
    isTimeout = false;

    // Acknowledge so the laptop can show the real link status
    udp.beginPacket(udp.remoteIP(), udp.remotePort());
    udp.print("ACK");
    udp.endPacket();

    // Display received command on Serial Monitor
    Serial.printf("[RECV] Command: %-12s | From: %s:%d\n", 
                  currentCommand.c_str(), 
                  udp.remoteIP().toString().c_str(), 
                  udp.remotePort());
  }

  // Watchdog Safety Check: If no packet received for 500ms, force STOP
  if (!isTimeout && (millis() - lastPacketTime > WATCHDOG_TIMEOUT_MS)) {
    isTimeout = true;
    currentCommand = "STOP";
    Serial.println("[WATCHDOG ALERT] Signal lost (>500ms). Forcing STOP!");
  }
}

