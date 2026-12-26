#!/usr/bin/env python3
"""
Stage 1: Laptop Webcam Hand Landmark Detection
Vision-Based Hand Gesture Controlled Smart Robot Car

Features:
- Captures webcam stream at 640x480 resolution.
- Flips frame horizontally for an intuitive mirror view.
- Configures MediaPipe Hands (1 hand, detection_conf=0.7, tracking_conf=0.6).
- Draws 21 landmarks & skeletal connections on detected hand.
- Displays detection status, handedness, confidence score, and real-time FPS.
- Exits gracefully on pressing 'q'.
"""

import sys
import time
import cv2
import mediapipe as mp


def main():
    # 1. Initialize Webcam
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("[ERROR] Cannot access webcam at index 0.")
        print("Please verify your camera connection and permissions.")
        sys.exit(1)

    # Set resolution to 640x480
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    # 2. Configure MediaPipe Hands
    mp_hands = mp.solutions.hands
    mp_drawing = mp.solutions.drawing_utils
    mp_drawing_styles = mp.solutions.drawing_styles

    hands = mp_hands.Hands(
        static_image_mode=False,
        max_num_hands=1,
        min_detection_confidence=0.7,
        min_tracking_confidence=0.6,
    )

    print("=" * 60)
    print(" Stage 1: Hand Landmark Detection Active")
    print(" - Tracking up to 1 hand at 640x480")
    print(" - Press 'q' inside the video window to quit")
    print("=" * 60)

    prev_time = time.time()
    fps = 0.0

    try:
        while True:
            success, frame = cap.read()
            if not success or frame is None:
                print("[WARNING] Empty frame received from webcam. Retrying...")
                continue

            # Flip horizontally for a natural mirror-view
            frame = cv2.flip(frame, 1)

            # Calculate smoothed FPS
            current_time = time.time()
            time_diff = current_time - prev_time
            prev_time = current_time
            if time_diff > 0:
                current_fps = 1.0 / time_diff
                fps = (0.9 * fps + 0.1 * current_fps) if fps > 0 else current_fps

            # Convert BGR to RGB for MediaPipe processing
            rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            rgb_frame.flags.writeable = False
            results = hands.process(rgb_frame)
            rgb_frame.flags.writeable = True

            # Draw top overlay card for clean readability
            cv2.rectangle(frame, (10, 10), (390, 85), (20, 20, 20), cv2.FILLED)
            cv2.rectangle(frame, (10, 10), (390, 85), (80, 80, 80), 1)

            # Display FPS
            cv2.putText(
                frame,
                f"FPS: {fps:.1f}",
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (255, 255, 255),
                2,
                cv2.LINE_AA,
            )

            # Check for hand detection
            if results.multi_hand_landmarks and results.multi_handedness:
                for hand_landmarks, handedness in zip(
                    results.multi_hand_landmarks, results.multi_handedness
                ):
                    # Draw 21 landmarks and skeletal connections
                    mp_drawing.draw_landmarks(
                        frame,
                        hand_landmarks,
                        mp_hands.HAND_CONNECTIONS,
                        mp_drawing_styles.get_default_hand_landmarks_style(),
                        mp_drawing_styles.get_default_hand_connections_style(),
                    )

                    label = handedness.classification[0].label
                    conf = handedness.classification[0].score

                    # Display Hand Detected status in GREEN
                    cv2.putText(
                        frame,
                        f"Hand Detected: {label} ({conf * 100:.1f}%)",
                        (20, 65),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        (0, 255, 0),
                        2,
                        cv2.LINE_AA,
                    )
            else:
                # Display No Hand Detected status in RED
                cv2.putText(
                    frame,
                    "No Hand Detected",
                    (20, 65),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 0, 255),
                    2,
                    cv2.LINE_AA,
                )

            # Show live output window
            cv2.imshow("Stage 1 - Hand Landmark Detection", frame)

            # Exit on 'q' key press
            if cv2.waitKey(1) & 0xFF == ord("q"):
                print("\n[INFO] 'q' pressed. Shutting down...")
                break

    finally:
        # 3. Clean up resources
        hands.close()
        cap.release()
        cv2.destroyAllWindows()
        print("[INFO] Camera released and windows closed.")


if __name__ == "__main__":
    main()

