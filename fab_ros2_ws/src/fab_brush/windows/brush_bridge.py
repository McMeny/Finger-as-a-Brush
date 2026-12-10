"""
Finger brush -> ROS 2 bridge.  RUN THIS ON WINDOWS (it needs the webcam + ESP32).

Tracks the finger marker (ArUco id 2) exactly like python/eval.py does, reads
the FSR from the ESP32 to know when the finger touches the paper, and:

  * streams every touching point over UDP to brush_node in WSL  (--host)
  * saves the strokes to a CSV for drive_drawn_path             (s / q)

Positions are sent in metres on the paper (y up), scaled from the printed
marker size, so no calibration file is needed.

Usage (from a Windows terminal, in this folder):
    python brush_bridge.py                          # record only, save CSV
    python brush_bridge.py --host 172.30.206.42     # also stream to WSL
                                                    # (brush_node prints the IP)
Keys in the camera window:
    q = quit (saves)   s = save CSV   c = clear strokes

Needs: opencv-python, numpy, pyserial (the same as python/eval.py).
"""

import argparse
import csv
import json
import os
import socket
import time

import cv2
import numpy as np
import serial

HERE = os.path.dirname(os.path.abspath(__file__))
STROKES_DIR = os.path.join(HERE, '..', 'strokes')

ap = argparse.ArgumentParser()
ap.add_argument('--host', help='WSL IP to stream to (printed by brush_node); omit to only record')
ap.add_argument('--port', type=int, default=5005)
ap.add_argument('--com', default='COM15', help='ESP32 serial port')
ap.add_argument('--cam', type=int, default=1, help='webcam index')
ap.add_argument('--tracked-id', type=int, default=2, help='ArUco id on the finger')
ap.add_argument('--marker-size', type=float, default=0.032, help='printed marker side (m)')
ap.add_argument('--threshold', type=int, default=1000, help='FSR value that counts as touching')
args = ap.parse_args()

ser = serial.Serial(args.com, 115200, timeout=0.05)
cap = cv2.VideoCapture(args.cam, cv2.CAP_DSHOW)
detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if args.host else None


def send(msg):
    if sock is not None:
        sock.sendto(json.dumps(msg).encode(), (args.host, args.port))


def save(strokes):
    rows = [(sid, x, y) for sid, pts in strokes.items() for x, y in pts]
    if not rows:
        print('Nothing to save.')
        return
    os.makedirs(STROKES_DIR, exist_ok=True)
    name = os.path.join(STROKES_DIR, time.strftime('stroke_%Y%m%d_%H%M%S.csv'))
    with open(name, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['stroke', 'x_m', 'y_m'])
        w.writerows((s, round(x, 5), round(y, 5)) for s, x, y in rows)
    print(f'Saved {len(rows)} points in {len(strokes)} stroke(s) to {os.path.normpath(name)}')


strokes = {}            # stroke id -> list of (x_m, y_m)
stroke_id = 0
touching = was_touching = False
m_per_px_hist = []      # recent marker-size scale estimates (median used)
unsaved = False

print(f"Streaming to {args.host}:{args.port}" if args.host else 'Recording only (no --host given)')

while True:
    ret, frame = cap.read()
    if not ret:
        break
    h, w = frame.shape[:2]

    # ---- FSR: is the finger touching? ----
    while ser.in_waiting:
        line = ser.readline().decode(errors='ignore').strip()
        if line.startswith('>fsr:'):
            value = line.split(':')[1]
            if value.isdigit():
                touching = int(value) > args.threshold

    if touching and not was_touching:
        stroke_id += 1
    if was_touching and not touching:
        send({'type': 'stroke_end', 'stroke': stroke_id})
    was_touching = touching

    # ---- finger marker ----
    brush_px = None
    corners, ids, _ = detector.detectMarkers(frame)
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        for marker_corner, marker_id in zip(corners, ids.flatten()):
            if marker_id != args.tracked_id:
                continue
            part = marker_corner.reshape((4, 2))
            top_left, _, bottom_right, _ = part
            # centre = midpoint of the top-left -> bottom-right diagonal (as in eval.py)
            cx = (int(top_left[0]) + int(bottom_right[0])) / 2.0
            cy = (int(top_left[1]) + int(bottom_right[1])) / 2.0
            brush_px = (int(cx), int(cy))

            side_px = np.linalg.norm(part - np.roll(part, -1, axis=0), axis=1).mean()
            m_per_px_hist = (m_per_px_hist + [args.marker_size / side_px])[-60:]
            m_per_px = float(np.median(m_per_px_hist))

            if touching:
                # metres on the paper: image centre at 0, y flipped so up is +y
                x_m, y_m = (cx - w / 2) * m_per_px, (h / 2 - cy) * m_per_px
                strokes.setdefault(stroke_id, []).append((x_m, y_m))
                send({'type': 'point', 'stroke': stroke_id, 'x': x_m, 'y': y_m})
                unsaved = True

    # ---- drawing ----
    for pts in strokes.values():
        if len(pts) > 1 and m_per_px_hist:
            s = float(np.median(m_per_px_hist))
            px = np.array([[x / s + w / 2, h / 2 - y / s] for x, y in pts], np.int32)
            cv2.polylines(frame, [px.reshape(-1, 1, 2)], False, (255, 0, 0), 3)
    if brush_px is not None:
        cv2.circle(frame, brush_px, 6, (0, 255, 255) if touching else (200, 200, 200), -1)

    status = [f"{'TOUCHING' if touching else 'lifted'}   strokes: {len(strokes)}   "
              f"points: {sum(map(len, strokes.values()))}",
              f"-> {args.host}:{args.port}" if args.host else 'recording only',
              'q quit+save   s save   c clear']
    for row, text in enumerate(status):
        y = 25 + row * 22
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)

    cv2.imshow('Finger brush bridge', frame)
    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'):
        break
    if key == ord('s'):
        save(strokes)
        unsaved = False
    if key == ord('c'):
        strokes.clear()
        unsaved = False
        print('Cleared')

if was_touching:
    send({'type': 'stroke_end', 'stroke': stroke_id})
if unsaved:
    save(strokes)
cap.release()
cv2.destroyAllWindows()
