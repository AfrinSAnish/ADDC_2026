#!/usr/bin/env python3
"""
Offline perception test — no ROS, no sim. Checks pyzbar + ArUco on an image or webcam,
and simulates the drone looking from a given height.

  python3 tools/test_qr_image.py src/description/models/qr_cache/materials/textures/qr.png
  python3 tools/test_qr_image.py --cam 0                      # live webcam, hold up a printed QR
  python3 tools/test_qr_image.py qr.png --simulate 0.42 2.5   # 0.42 m QR seen from 2.5 m
"""
import argparse
import math
import cv2
import numpy as np
from pyzbar.pyzbar import decode, ZBarSymbol


def check(gray):
    out = [r.data.decode() for r in decode(gray, symbols=[ZBarSymbol.QRCODE])]
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        _, ids, _ = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(gray)
    else:
        _, ids, _ = cv2.aruco.detectMarkers(gray, d)
    return out, (ids.flatten().tolist() if ids is not None else [])


def simulate(gray, qr_m, alt, hfov_deg=80, width=1280):
    footprint = 2 * alt * math.tan(math.radians(hfov_deg) / 2)
    px = max(8, int(width * qr_m / footprint))
    small = cv2.resize(gray, (px, px), interpolation=cv2.INTER_AREA)
    canvas = np.full((int(width * 0.75), width), 120, np.uint8)
    y, x = canvas.shape[0] // 2 - px // 2, width // 2 - px // 2
    canvas[y:y + px, x:x + px] = small
    print(f'QR would be ~{px} px wide in a {width}px frame at {alt} m')
    return canvas


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('image', nargs='?')
    ap.add_argument('--cam', type=int)
    ap.add_argument('--simulate', nargs=2, type=float, metavar=('QR_M', 'ALT'))
    a = ap.parse_args()
    if a.cam is not None:
        cap = cv2.VideoCapture(a.cam)
        while True:
            ok, f = cap.read()
            if not ok:
                break
            g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
            qr, ids = check(g)
            cv2.putText(f, f'QR {qr} ArUco {ids}', (10, 30), 0, 0.8, (0, 0, 255), 2)
            cv2.imshow('test', f)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    else:
        g = cv2.imread(a.image, cv2.IMREAD_GRAYSCALE)
        if a.simulate:
            g = simulate(g, *a.simulate)
        print('QR:', *check(g)[:1], ' ArUco ids:', check(g)[1])
