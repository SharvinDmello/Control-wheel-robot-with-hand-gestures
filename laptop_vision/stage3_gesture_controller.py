#!/usr/bin/env python3
"""
Stage 3: Laptop Vision Gesture Controller with Real-Time UDP Wireless Transmitter
Vision-Based Hand Gesture Controlled Smart Robot Car

Features:
- Transmits real-time gesture commands over UDP directly to the ESP32 Access Point.
- Targets: 192.168.4.1:4210 (Default ESP32 SoftAP IP & Port).
- Rate-limited transmission (25 Hz heartbeat + immediate change triggers).
- Automatic failsafe shutdown: Sends 'STOP' on exit or when hand is lost.
- Cockpit HUD displays link status (based on ACKs from the car) and packet counter.
"""

import socket
import sys
import time
from collections import deque
import cv2
import mediapipe as mp
import numpy as np

# Network Configuration
ESP32_AP_IP = "192.168.4.1"
ESP32_UDP_PORT = 4210
TX_RATE_HZ = 25  # 25 packets per second
TX_INTERVAL = 1.0 / TX_RATE_HZ
LINK_TIMEOUT_S = 1.0  # Link is considered lost after this long without an ACK


class UdpSender:
    def __init__(self, target_ip: str = ESP32_AP_IP, target_port: int = ESP32_UDP_PORT):
        self.target_ip = target_ip
        self.target_port = target_port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.packets_sent = 0
        self.last_sent_time = 0.0
        self.last_command = ""
        self.last_ack_time = None

    def send(self, command: str, force: bool = False):
        curr_time = time.time()
        # Send immediately if command changed, or periodically as a heartbeat
        if force or (command != self.last_command) or (curr_time - self.last_sent_time >= TX_INTERVAL):
            try:
                msg = command.encode("utf-8")
                self.sock.sendto(msg, (self.target_ip, self.target_port))
                self.packets_sent += 1
                self.last_sent_time = curr_time
                self.last_command = command
            except OSError:
                pass  # Not on the car's Wi-Fi; the HUD reports the missing ACKs

    def poll_link(self) -> bool:
        """Reads pending ACKs and returns True if the car has replied recently."""
        while True:
            try:
                data, addr = self.sock.recvfrom(64)
            except OSError:  # Nothing left to read
                break
            if data == b"ACK" and addr[0] == self.target_ip:
                self.last_ack_time = time.monotonic()
        return self.last_ack_time is not None and time.monotonic() - self.last_ack_time < LINK_TIMEOUT_S

    def close(self):
        try:
            # Send final stop signal
            for _ in range(3):
                self.sock.sendto(b"STOP", (self.target_ip, self.target_port))
                time.sleep(0.01)
            self.sock.close()
        except Exception:
            pass


class GestureClassifier:
    def __init__(self, debounce_frames: int = 5):
        self.debounce_frames = debounce_frames
        self.history = deque(maxlen=debounce_frames)
        self.active_command = "STOP"
        self.consecutive_no_hand = 0

    @staticmethod
    def _euclidean(p1, p2):
        return np.hypot(p1[0] - p2[0], p1[1] - p2[1])

    def detect_finger_states(self, lm, handedness_label: str):
        wrist = (lm[0].x, lm[0].y)
        pinky_mcp = (lm[17].x, lm[17].y)

        # Thumb
        thumb_tip = (lm[4].x, lm[4].y)
        thumb_ip = (lm[3].x, lm[3].y)
        dist_thumb_pinky = self._euclidean(thumb_tip, pinky_mcp)
        dist_ip_pinky = self._euclidean(thumb_ip, pinky_mcp)
        thumb_extended = dist_thumb_pinky > (dist_ip_pinky * 1.15)

        # 4 Fingers
        finger_indices = [
            (8, 6, 5),    # Index
            (12, 10, 9),  # Middle
            (16, 14, 13), # Ring
            (20, 18, 17), # Pinky
        ]

        fingers_extended = [thumb_extended]
        for tip_idx, pip_idx, mcp_idx in finger_indices:
            tip = (lm[tip_idx].x, lm[tip_idx].y)
            pip = (lm[pip_idx].x, lm[pip_idx].y)
            mcp = (lm[mcp_idx].x, lm[mcp_idx].y)

            dist_tip_wrist = self._euclidean(tip, wrist)
            dist_pip_wrist = self._euclidean(pip, wrist)
            dist_mcp_wrist = self._euclidean(mcp, wrist)

            is_extended = (dist_tip_wrist > dist_pip_wrist * 1.10) and (dist_tip_wrist > dist_mcp_wrist * 1.20)
            fingers_extended.append(is_extended)

        return fingers_extended

    def calculate_palm_tilt(self, lm):
        wrist = (lm[0].x, lm[0].y)
        middle_mcp = (lm[9].x, lm[9].y)
        dx = middle_mcp[0] - wrist[0]
        dy = middle_mcp[1] - wrist[1]
        return float(np.degrees(np.arctan2(dx, -dy)))

    def classify(self, lm, handedness_label: str):
        finger_states = self.detect_finger_states(lm, handedness_label)
        thumb, index, middle, ring, pinky = finger_states
        num_fingers = sum(finger_states)
        palm_tilt = self.calculate_palm_tilt(lm)

        raw_command = "STOP"

        if num_fingers == 0 or (num_fingers == 1 and thumb):
            raw_command = "STOP"
        elif index and middle and not ring and not pinky:
            raw_command = "BACKWARD"
        elif (index and middle and ring and not pinky and not thumb) or (thumb and index and middle and not ring and not pinky):
            raw_command = "BACKWARD"
        elif num_fingers >= 4:
            if palm_tilt < -22.0:
                raw_command = "ROTATE_LEFT"
            elif palm_tilt > 22.0:
                raw_command = "ROTATE_RIGHT"
            else:
                raw_command = "FORWARD"
        elif index and not middle and not ring and not pinky:
            if palm_tilt < -10.0:
                raw_command = "ROTATE_LEFT"
            elif palm_tilt > 10.0:
                raw_command = "ROTATE_RIGHT"
            else:
                raw_command = "STOP"  # Pointing straight up is ambiguous
        else:
            raw_command = "STOP"

        return raw_command, finger_states, palm_tilt, num_fingers

    def update(self, lm=None, handedness_label: str = "Right"):
        if lm is None:
            self.consecutive_no_hand += 1
            if self.consecutive_no_hand >= 2:
                self.history.clear()
                self.active_command = "STOP"
            # A single dropped frame keeps the current command; the second one stops the car
            hand_visible = self.consecutive_no_hand < 2
            return self.active_command, [False] * 5, 0.0, 0, hand_visible

        self.consecutive_no_hand = 0
        raw_cmd, finger_states, palm_tilt, num_fingers = self.classify(lm, handedness_label)

        self.history.append(raw_cmd)
        if self.history.count(raw_cmd) >= (self.debounce_frames - 1):
            self.active_command = raw_cmd

        return self.active_command, finger_states, palm_tilt, num_fingers, True


# --- UI Styling Palette ---

COLOR_THEME = {
    "FORWARD": (40, 225, 75),       # Neon Green
    "ROTATE_LEFT": (0, 195, 255),   # Cyber Amber
    "ROTATE_RIGHT": (0, 195, 255),  # Cyber Amber
    "BACKWARD": (245, 160, 30),     # Electric Cyan
    "STOP": (45, 45, 235),          # Bright Red
}

BADGE_TEXT_MAP = {
    "FORWARD": "^ FORWARD ^",
    "ROTATE_LEFT": "< ROTATE LEFT <",
    "ROTATE_RIGHT": "> ROTATE RIGHT >",
    "BACKWARD": "v BACKWARD v",
    "STOP": "[ STOP ]",
}


def draw_card(frame, x1, y1, x2, y2, bg=(16, 16, 22), border=(60, 60, 75), alpha=0.88):
    overlay = frame.copy()
    cv2.rectangle(overlay, (x1, y1), (x2, y2), bg, cv2.FILLED)
    cv2.addWeighted(overlay, alpha, frame, 1 - alpha, 0, frame)
    cv2.rectangle(frame, (x1, y1), (x2, y2), border, 1, cv2.LINE_AA)


def draw_centered_text(img, text, cx, cy, font, scale, color, thickness=1):
    (tw, th), _ = cv2.getTextSize(text, font, scale, thickness)
    x = cx - tw // 2
    y = cy + th // 2
    cv2.putText(img, text, (x, y), font, scale, color, thickness, cv2.LINE_AA)
    return tw, th


def draw_tilt_gauge(frame, cx, cy, tilt, max_tilt=45.0, deadzone=22.0):
    bar_w = 180
    half_w = bar_w // 2
    x_start = cx - half_w
    x_end = cx + half_w

    cv2.line(frame, (x_start, cy), (x_end, cy), (65, 65, 75), 2, cv2.LINE_AA)
    dz_px = int((deadzone / max_tilt) * half_w)
    cv2.line(frame, (cx - dz_px, cy - 4), (cx - dz_px, cy + 4), (95, 95, 115), 1, cv2.LINE_AA)
    cv2.line(frame, (cx + dz_px, cy - 4), (cx + dz_px, cy + 4), (95, 95, 115), 1, cv2.LINE_AA)
    cv2.line(frame, (cx, cy - 5), (cx, cy + 5), (145, 145, 165), 2, cv2.LINE_AA)

    clamped_tilt = max(-max_tilt, min(max_tilt, tilt))
    offset_px = int((clamped_tilt / max_tilt) * half_w)
    pointer_x = cx + offset_px

    is_turning = abs(tilt) > deadzone
    pt_color = (0, 195, 255) if is_turning else (40, 225, 75)

    cv2.circle(frame, (pointer_x, cy), 5, pt_color, cv2.FILLED, cv2.LINE_AA)
    cv2.circle(frame, (pointer_x, cy), 7, (240, 240, 240), 1, cv2.LINE_AA)

    cv2.putText(frame, "< L", (x_start - 24, cy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (160, 160, 170), 1, cv2.LINE_AA)
    cv2.putText(frame, "R >", (x_end + 7, cy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (160, 160, 170), 1, cv2.LINE_AA)

    if is_turning:
        angle_str = f"STEER: {tilt:+.0f} deg"
        text_color = (0, 195, 255)
    else:
        angle_str = "STEER: CENTER"
        text_color = (150, 150, 160)
    draw_centered_text(frame, angle_str, cx, cy + 16, cv2.FONT_HERSHEY_SIMPLEX, 0.36, text_color, 1)


def draw_finger_pills(frame, center_x, cy, finger_states):
    labels = ["T", "I", "M", "R", "P"]
    spacing = 27
    total_w = (len(labels) - 1) * spacing
    start_x = center_x - (total_w // 2)

    for i, (label, is_active) in enumerate(zip(labels, finger_states)):
        cx = start_x + (i * spacing)
        if is_active:
            cv2.circle(frame, (cx, cy), 10, (40, 225, 75), cv2.FILLED, cv2.LINE_AA)
            cv2.circle(frame, (cx, cy), 11, (200, 255, 200), 1, cv2.LINE_AA)
            text_color = (15, 25, 15)
        else:
            cv2.circle(frame, (cx, cy), 10, (35, 35, 45), cv2.FILLED, cv2.LINE_AA)
            cv2.circle(frame, (cx, cy), 11, (70, 70, 85), 1, cv2.LINE_AA)
            text_color = (120, 120, 135)

        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.40, 1)
        cv2.putText(frame, label, (cx - tw // 2, cy + th // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.40, text_color, 1, cv2.LINE_AA)


def draw_hud(frame, command: str, finger_states, tilt: float, num_fingers: int, hand_visible: bool, fps: float, handedness: str, udp_sender: UdpSender):
    h, w, _ = frame.shape

    # 1. TOP TELEMETRY CARD (x: 10 to 630, y: 10 to 110)
    draw_card(frame, 10, 10, w - 10, 110)

    # Column Dividers
    cv2.line(frame, (175, 18), (175, 102), (45, 45, 55), 1, cv2.LINE_AA)
    cv2.line(frame, (465, 18), (465, 102), (45, 45, 55), 1, cv2.LINE_AA)

    # --- LEFT SECTION: System & Wi-Fi Telemetry ---
    cv2.putText(frame, f"FPS: {fps:.1f}", (24, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (230, 230, 240), 1, cv2.LINE_AA)
    
    wifi_str = f"UDP: {udp_sender.target_ip}:{udp_sender.target_port}"
    cv2.putText(frame, wifi_str, (24, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (140, 190, 255), 1, cv2.LINE_AA)

    if udp_sender.poll_link():
        link_str, link_color = f"LINK OK  TX: {udp_sender.packets_sent}", (0, 220, 140)
    else:
        link_str, link_color = "LINK: NO REPLY", (45, 45, 235)
    cv2.putText(frame, link_str, (24, 74), cv2.FONT_HERSHEY_SIMPLEX, 0.38, link_color, 1, cv2.LINE_AA)

    if hand_visible:
        cv2.circle(frame, (28, 94), 4, (40, 225, 75), cv2.FILLED, cv2.LINE_AA)
        cv2.putText(frame, f"HAND: {handedness.upper()}", (38, 98), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (40, 225, 75), 1, cv2.LINE_AA)
    else:
        cv2.circle(frame, (28, 94), 4, (45, 45, 235), cv2.FILLED, cv2.LINE_AA)
        cv2.putText(frame, "FAIL-SAFE ENGAGED", (38, 98), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (45, 45, 235), 1, cv2.LINE_AA)

    # --- CENTER SECTION: Command Badge & Steering Gauge ---
    cx_center = 320
    badge_cy = 40
    badge_w = 230
    badge_h = 36

    if not hand_visible:
        badge_text = "! NO HAND (STOP) !"
        badge_color = (45, 45, 235)
        badge_bg = (30, 15, 18)
    else:
        badge_color = COLOR_THEME.get(command, (45, 45, 235))
        badge_text = BADGE_TEXT_MAP.get(command, command)
        badge_bg = (20, 24, 28)

    bx1 = cx_center - badge_w // 2
    by1 = badge_cy - badge_h // 2
    bx2 = cx_center + badge_w // 2
    by2 = badge_cy + badge_h // 2
    cv2.rectangle(frame, (bx1, by1), (bx2, by2), badge_bg, cv2.FILLED)
    cv2.rectangle(frame, (bx1, by1), (bx2, by2), badge_color, 2, cv2.LINE_AA)
    draw_centered_text(frame, badge_text, cx_center, badge_cy, cv2.FONT_HERSHEY_DUPLEX, 0.62, badge_color, 1)

    if hand_visible:
        draw_tilt_gauge(frame, cx_center, 84, tilt)
    else:
        draw_centered_text(frame, "TRANSMITTING [ STOP ]", cx_center, 84, cv2.FONT_HERSHEY_SIMPLEX, 0.38, (120, 120, 140), 1)

    # --- RIGHT SECTION: Finger Telemetry ---
    cx_right = 548
    draw_centered_text(frame, "FINGERS DETECTED", cx_right, 30, cv2.FONT_HERSHEY_SIMPLEX, 0.38, (170, 170, 185), 1)
    draw_finger_pills(frame, cx_right, 58, finger_states)
    active_str = f"COUNT: {num_fingers} / 5" if hand_visible else "COUNT: 0 / 5"
    draw_centered_text(frame, active_str, cx_right, 88, cv2.FONT_HERSHEY_SIMPLEX, 0.38, (140, 140, 155), 1)

    # 2. BOTTOM LEGEND CARD
    draw_card(frame, 10, h - 45, w - 10, h - 10)
    legend_text = "PALM: FORWARD   |   TILT: ROTATE L/R   |   PEACE: BACKWARD   |   FIST: STOP"
    draw_centered_text(frame, legend_text, w // 2, h - 28, cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 220, 230), 1)


def main():
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("[ERROR] Cannot access webcam index 0.")
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    # Initialize UDP Sender
    udp_sender = UdpSender(target_ip=ESP32_AP_IP, target_port=ESP32_UDP_PORT)

    # Configure MediaPipe
    mp_hands = mp.solutions.hands
    mp_drawing = mp.solutions.drawing_utils
    landmark_spec = mp_drawing.DrawingSpec(color=(0, 255, 200), thickness=2, circle_radius=2)
    connection_spec = mp_drawing.DrawingSpec(color=(235, 235, 235), thickness=1, circle_radius=1)

    hands = mp_hands.Hands(
        static_image_mode=False,
        max_num_hands=1,
        min_detection_confidence=0.7,
        min_tracking_confidence=0.6,
    )

    classifier = GestureClassifier(debounce_frames=5)

    print("=" * 65)
    print(" Stage 3: Wireless Robot Car Gesture Controller Active")
    print(f" - Sending UDP packets to {ESP32_AP_IP}:{ESP32_UDP_PORT}")
    print(" - Press 'q' inside video window to exit safely")
    print("=" * 65)

    prev_time = time.time()
    fps = 0.0

    try:
        while True:
            success, frame = cap.read()
            if not success or frame is None:
                continue

            frame = cv2.flip(frame, 1)

            curr_time = time.time()
            dt = curr_time - prev_time
            prev_time = curr_time
            if dt > 0:
                fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps > 0 else 1.0 / dt

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            rgb.flags.writeable = False
            results = hands.process(rgb)
            rgb.flags.writeable = True

            active_lm = None
            handedness_str = "None"

            if results.multi_hand_landmarks and results.multi_handedness:
                active_lm = results.multi_hand_landmarks[0].landmark
                handedness_str = results.multi_handedness[0].classification[0].label

                mp_drawing.draw_landmarks(
                    frame,
                    results.multi_hand_landmarks[0],
                    mp_hands.HAND_CONNECTIONS,
                    landmark_spec,
                    connection_spec,
                )

            # Classify gesture with temporal debouncing & fail-safe
            command, finger_states, tilt, num_fingers, hand_visible = classifier.update(
                active_lm, handedness_str
            )

            # Transmit command wirelessly over UDP
            udp_sender.send(command)

            # Draw HUD
            draw_hud(frame, command, finger_states, tilt, num_fingers, hand_visible, fps, handedness_str, udp_sender)

            cv2.imshow("Wireless Robot Car Controller - Stage 3", frame)

            if cv2.waitKey(1) & 0xFF == ord("q"):
                print("\n[INFO] 'q' pressed. Sending STOP and shutting down...")
                break

    finally:
        udp_sender.close()
        hands.close()
        cap.release()
        cv2.destroyAllWindows()
        print("[INFO] Wireless controller shut down cleanly.")


if __name__ == "__main__":
    main()

