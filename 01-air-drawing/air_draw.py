"""Air drawing with hand tracking.

Pinch thumb and index finger to draw, release to lift the pen.
Keys: c = clear, q = quit.
"""

import cv2
import mediapipe as mp
import math


INDEX_TIP = 8
THUMB_TIP = 4
MIDDLE_BASE = 9
WRIST = 0
PINCH_THRESHOLD = 0.6   # chosen by printing the ratio with fingers pinched vs. open
DOT_RADIUS = 12
LINE_THICKNESS = 5
GREEN = (0, 255, 0)
RED = (0, 0, 255)


def main():
    cap = cv2.VideoCapture(0)
    hands = mp.solutions.hands.Hands(max_num_hands=1)
    drawer = mp.solutions.drawing_utils

    try:
        points = []
        was_down = False
        while True:
            ret, frame = cap.read()
            if not ret:              # camera gave no frame -> stop
                break
            frame = cv2.flip(frame, 1)   # mirror view, feels natural
            h, w, _ = frame.shape
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            result = hands.process(rgb)
            
            if result.multi_hand_landmarks is not None:
                
                hand = result.multi_hand_landmarks[0]   # dealing with just one hand for now
                drawer.draw_landmarks(frame, hand, mp.solutions.hands.HAND_CONNECTIONS)

                # landmarks are normalised to 0-1, therefore we convert them to pixels                
                thumb = to_pixels(hand.landmark[THUMB_TIP], w, h)
                index = to_pixels(hand.landmark[INDEX_TIP], w, h)
                pinch_dist = math.dist(thumb, index)

                middle = to_pixels(hand.landmark[MIDDLE_BASE], w, h)
                wrist = to_pixels(hand.landmark[WRIST], w, h)
                hand_size = math.dist(middle, wrist)    # calculated because we want the pinch to be the same if the hand is closer to the camera

                ratio = pinch_dist / hand_size
                pen_down = ratio < PINCH_THRESHOLD 
                
                if pen_down:
                    cv2.circle(frame, index, DOT_RADIUS, GREEN, -1)
                    if not was_down:
                        was_down = pen_down
                        points.append([])
                    points[-1].append(index)
                else:
                    cv2.circle(frame, index, DOT_RADIUS, RED, -1)
                    was_down = False
            else:
                was_down = False

            # draw all strokes
            for p in points:
                for p1, p2 in zip(p, p[1:]):
                    cv2.line(frame, p1, p2, GREEN, LINE_THICKNESS)
        
            cv2.imshow("hand", frame)

            key = cv2.waitKey(1) & 0xFF
            if key == ord('c'):     # press c to delete line
                points = []
                was_down = False
            elif key == ord('q'):   # press q to quit
                break
    finally:
        cap.release()            # free the webcam
        cv2.destroyAllWindows()  # close the window


def to_pixels(landmark, w, h):
    return int(landmark.x * w), int(landmark.y * h)


if __name__ == "__main__":
    main()