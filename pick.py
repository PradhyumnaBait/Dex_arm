import time
import cv2
import numpy as np
import serial

PORT = "COM8"
CAM_INDEX = 1

HSV_LOW = np.array([100, 125, 61])
HSV_HIGH = np.array([127, 255, 255])

X_MULT, Y_MULT = 300.0, 260.0
CENTER_X, CENTER_Y = 0.0, 300.0
PICK_Z = 45.0
SAFE_Z = PICK_Z + 50.0          # 95.0 mm (watch top travel limit)
PLACE_X, PLACE_Y, PLACE_Z = -180.0, 200.0, PICK_Z

def send(ser, cmd, wait=0.2):
    ser.write((cmd + "\n").encode())
    ser.flush()
    time.sleep(wait)

def find_blue():
    cap = cv2.VideoCapture(CAM_INDEX, cv2.CAP_DSHOW)
    time.sleep(0.8)
    ok, frame = False, None
    for _ in range(20):
        ok, frame = cap.read()
    cap.release()
    if not ok or frame is None:
        raise RuntimeError("Camera read failed")

    cv2.imwrite("debug_frame.jpg", frame)
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, HSV_LOW, HSV_HIGH)
    cv2.imwrite("debug_mask.jpg", mask)

    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cnts = [c for c in cnts if cv2.contourArea(c) > 200]
    if not cnts:
        raise RuntimeError("No blue block found — check debug_frame.jpg & debug_mask.jpg")

    c = max(cnts, key=cv2.contourArea)
    m = cv2.moments(c)
    cx = m["m10"] / m["m00"]
    cy = m["m01"] / m["m00"]

    arm_x = CENTER_X + ((cx - w / 2) / w) * X_MULT
    arm_y = CENTER_Y - ((cy - h / 2) / h) * Y_MULT
    return round(arm_x, 1), round(arm_y, 1)


x, y = find_blue()
print(f"Picking at X={x}, Y={y}, Z={PICK_Z}")

with serial.Serial(PORT, 115200, timeout=2) as ser:
    time.sleep(2)
    send(ser, "G90", 0.1)                                  # absolute mode
    send(ser, "M1000", 0.35)                               # 1. open gripper
    send(ser, "M1002", 0.15)                               #    neutral/vent
    send(ser, f"G0 X{x} Y{y} Z{SAFE_Z} F3000", 1.5)        # 2. move above block
    send(ser, f"G0 Z{PICK_Z} F1500", 1.0)                  #    lower to block
    send(ser, "M1001", 0.7)                                # 3. grip block
    send(ser, f"G0 Z{SAFE_Z} F1500", 1.0)                  # 4. lift
    send(ser, f"G0 X{PLACE_X} Y{PLACE_Y} Z{SAFE_Z} F3000", 1.8)
    send(ser, f"G0 Z{PLACE_Z} F1500", 1.0)                 #    lower at drop
    send(ser, "M1000", 0.35)                               # 5. open to release
    send(ser, "M1002", 0.15)                               #    neutral/vent
    send(ser, "M1003", 0.1)                                #    pump off
    send(ser, f"G0 Z{SAFE_Z} F1500", 1.0)                  #    lift clear
