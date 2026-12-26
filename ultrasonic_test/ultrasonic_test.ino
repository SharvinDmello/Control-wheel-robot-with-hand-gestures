/*
 * ESP32 HC-SR04 Ultrasonic Sensor Verification Sketch
 * 
 * Hardware Connections:
 * - ESP32 V5 / VIN (or external 5V) -> HC-SR04 VCC
 * - ESP32 GND                      -> HC-SR04 GND
 * - ESP32 GPIO 18 (D18)            -> HC-SR04 Trig
 * - ESP32 GPIO 19 (D19)            -> HC-SR04 Echo (via voltage divider)
 *
 * Voltage Divider on Echo Pin:
 *   HC-SR04 Echo (5V) --- [ 1kΩ ] ---+--- GPIO 19 (ESP32)
 *                                    |
 *                                 [ 2.2kΩ ]
 *                                    |
 *                                   GND
 *   (Calculated output: 5V * 2.2 / (1 + 2.2) ≈ 3.43V, safe for ESP32 3.3V logic)
 */

// Pin Definitions
const int TRIG_PIN = 18;  // GPIO 18 connected to HC-SR04 Trig
const int ECHO_PIN = 19;  // GPIO 19 connected to HC-SR04 Echo

// Maximum timeout for pulseIn: 30ms (30,000 microseconds)
// Speed of sound is ~343 m/s (0.0343 cm/µs). 
// Round-trip for 400 cm is ~23,323 µs; 30,000 µs prevents blocking when no echo returns.
const unsigned long TIMEOUT_US = 30000UL;

void setup() {
  // Initialize Serial communication at 115200 baud
  Serial.begin(115200);

  // Allow serial port to stabilize
  delay(1000);
  Serial.println("\n--- ESP32 HC-SR04 Ultrasonic Sensor Test ---");

  // Configure pin modes
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Ensure trigger pin starts LOW
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(10);
}

void loop() {
  // 1. Ensure a clean LOW signal before sending the pulse
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  // 2. Send a 10µs HIGH pulse to trigger the sensor
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // 3. Read the Echo pulse duration in microseconds (with 30ms timeout)
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, TIMEOUT_US);

  // 4. Calculate distance in centimetres:
  // Speed of sound in air ≈ 0.0343 cm/µs.
  // Distance = (Time * Speed) / 2 (accounting for round trip)
  float distance = (duration * 0.0343f) / 2.0f;

  // 5. Output reading to Serial Monitor
  // If duration is 0 (timed out / no echo) or calculated distance > 400 cm, report out of range.
  if (duration == 0 || distance > 400.0f) {
    Serial.println("Distance: Out of range (> 400 cm or no echo)");
  } else {
    Serial.print("Distance: ");
    Serial.print(distance, 1);  // Print distance formatted to 1 decimal place
    Serial.println(" cm");
  }

  // 6. Wait 500ms before taking the next reading
  delay(500);
}

