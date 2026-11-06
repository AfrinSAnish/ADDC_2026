#!/usr/bin/env python3
"""
Generate the QR + ArUco textures for the sim cache (and printable versions for the field).

  python3 tools/generate_markers.py --digits 48 --aruco-id 7

Writes:
  src/description/models/qr_cache/materials/textures/qr.png
  src/description/models/qr_cache/materials/textures/aruco.png
Re-run `colcon build` afterwards (or use --symlink-install) so Gazebo sees the new texture.
"""
import argparse
import os
import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'src', 'description', 'models', 'qr_cache', 'materials', 'textures')


def make_qr(text, size=1024):
    enc = cv2.QRCodeEncoder.create()
    img = enc.encode(text)                      # 1 px per module, includes quiet zone
    img = cv2.resize(img, (size, size), interpolation=cv2.INTER_NEAREST)
    return img


def make_aruco(marker_id, dict_name='DICT_4X4_50', size=1024):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    inner = int(size * 0.75)
    if hasattr(cv2.aruco, 'generateImageMarker'):
        m = cv2.aruco.generateImageMarker(d, marker_id, inner)
    else:
        m = cv2.aruco.drawMarker(d, marker_id, inner)
    img = np.full((size, size), 255, np.uint8)
    o = (size - inner) // 2
    img[o:o + inner, o:o + inner] = m
    return img


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--digits', default='48', help='QR payload (rulebook: 2 digits)')
    ap.add_argument('--aruco-id', type=int, default=7)
    ap.add_argument('--out', default=OUT)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    cv2.imwrite(os.path.join(a.out, 'qr.png'), make_qr(a.digits))
    cv2.imwrite(os.path.join(a.out, 'aruco.png'), make_aruco(a.aruco_id))
    print(f'Wrote qr.png ("{a.digits}") and aruco.png (id {a.aruco_id}) to {os.path.abspath(a.out)}')
