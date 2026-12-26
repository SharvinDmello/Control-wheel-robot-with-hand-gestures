# Gesture Controlled Robot Car

Drive an ESP32 robot car with hand gestures. A laptop webcam tracks your hand with MediaPipe, classifies the gesture and sends commands to the car over Wi-Fi.

```
Webcam -> MediaPipe -> gesture classifier -> UDP over Wi-Fi -> ESP32 -> L298N -> motors
```

## Gestures

| Gesture | Command |
|---|---|
| Open palm, upright | Forward |
| Open palm, tilted more than 22° | Rotate left / right |
| Index finger, tilted more than 10° | Rotate left / right |
| Peace sign | Backward |
| Fist, or no hand in view | Stop |

## Safety features

- **Hand lost:** the car stops when no hand is seen for two frames in a row.
- **Signal lost:** the car stops if no command arrives for 500 ms.
- **Obstacle ahead:** forward motion is blocked within 20 cm of an object, and released after three clear readings in a row.
- **Sensor failure:** forward motion is also blocked if the ultrasonic sensor does not respond. The car will not drive forward without a working sensor.

There is no obstacle detection while reversing or rotating. Test with the wheels off the ground first.

## Hardware

- ESP32 development board
- L298N motor driver
- 4-wheel robot chassis with DC motors
- HC-SR04 ultrasonic sensor
- 1 kΩ and 2.2 kΩ resistors
- Battery suitable for your motors
- Laptop with a webcam and Wi-Fi

### Wiring

| ESP32 pin | Connects to |
|---|---|
| GPIO 25 | L298N ENA |
| GPIO 26 | L298N IN1 |
| GPIO 27 | L298N IN2 |
| GPIO 14 | L298N IN3 |
| GPIO 12 | L298N IN4 |
| GPIO 13 | L298N ENB |
| GPIO 18 | HC-SR04 Trig |
| GPIO 19 | HC-SR04 Echo, through the voltage divider |
| VIN / 5V | HC-SR04 VCC |
| GND | L298N GND and HC-SR04 GND |

L298N channel A (IN1/IN2) drives the right wheels and channel B (IN3/IN4) the left wheels. Remove the ENA and ENB jumpers, since the ESP32 controls those pins.

The HC-SR04 Echo pin outputs 5 V, which can damage the ESP32. Use a divider:

```
Echo ---[ 1 kΩ ]---+--- GPIO 19
                   |
               [ 2.2 kΩ ]
                   |
                  GND
```

> **GPIO 12** is an ESP32 boot-configuration pin. If the board fails to boot with the motor driver connected, move IN4 to a free pin such as GPIO 23 and update `IN4` in the sketches.

## Setup

### 1. Flash the ESP32

1. Install the [Arduino IDE](https://www.arduino.cc/en/software) and the **esp32** boards package by Espressif.
2. In `esp32_firmware/stage4_robot_car/`, copy `secrets.example.h` to `secrets.h` and set your own Wi-Fi password (8 to 63 characters).
3. Open `stage4_robot_car.ino`, select your board and port, and upload.

### 2. Install the laptop software

Tested with Python 3.12.

```bash
cd laptop_vision
python3 -m venv venv
source venv/bin/activate      # Windows: venv\Scripts\activate
pip install -r requirements.txt
```

### 3. Drive

1. Power on the car.
2. Connect the laptop to the `RobotCar_AP` Wi-Fi network.
3. Run the controller from `laptop_vision/`:

   ```bash
   python stage3_gesture_controller.py
   ```

4. Check that the display shows **LINK OK**, then show your hand to the camera.
5. Press `q` in the video window to stop the car and quit.

## Project structure

| Path | Purpose |
|---|---|
| `laptop_vision/stage1_hand_detection.py` | Webcam and hand tracking check |
| `laptop_vision/stage2_gesture_recognition.py` | Gesture recognition without the car |
| `laptop_vision/stage3_gesture_controller.py` | **Main laptop program** |
| `ultrasonic_test/` | HC-SR04 test |
| `esp32_firmware/motor_test/` | Motor and wiring test |
| `esp32_firmware/stage3_wireless_receiver/` | Wi-Fi test without motors (also needs `secrets.h`) |
| `esp32_firmware/stage4_robot_car/` | **Main car firmware** |

## Troubleshooting

| Problem | Try this |
|---|---|
| `LINK: NO REPLY` | Connect to `RobotCar_AP` and check that the car is powered. Current firmware is required, as older versions do not reply. |
| Car turns but will not go forward | Check the ultrasonic sensor wiring and the Serial Monitor at 115200 baud. |
| A side spins the wrong way | Swap that side's two motor wires at the L298N. |
| Webcam not found | Close other apps using it, or change the index in `cv2.VideoCapture(0)`. |
| Compile error about `secrets.h` | Complete step 2 of flashing the ESP32. |
