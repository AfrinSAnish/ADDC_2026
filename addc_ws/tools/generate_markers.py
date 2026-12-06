#!/usr/bin/env python3
"""
Generate the QR + ArUco textures for the sim cache (and printable versions for the field).

  python3 tools/generate_markers.py --digits 48 --aruco-id 7

Writes:
  src/description/models/qr_cache/materials/textures/qr.png
  src/description/models/qr_cache/materials/textures/aruco.png
  src/description/models/landing_pad/materials/textures/pad.png    (ArUco --pad-id, default 0)
  src/description/models/decoy_sheet/materials/textures/decoy.png  (A3 checkerboard, no code)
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


def make_decoy(w=594, h=840, border=60, sq=40):
    img = np.full((h, w), 255, np.uint8)
    for y in range(border, h - border, sq):
        for x in range(border, w - border, sq):
            if ((x - border) // sq + (y - border) // sq) % 2 == 0:
                img[y:min(y + sq, h - border), x:min(x + sq, w - border)] = 0
    return img


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--digits', default='48', help='QR payload (rulebook: 2 digits)')
    ap.add_argument('--aruco-id', type=int, default=7)
    ap.add_argument('--out', default=OUT)
    ap.add_argument('--pad-id', type=int, default=0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    cv2.imwrite(os.path.join(a.out, 'qr.png'), make_qr(a.digits))
    cv2.imwrite(os.path.join(a.out, 'aruco.png'), make_aruco(a.aruco_id))
    models = os.path.join(a.out, '..', '..', '..')
    for sub_dir, fname, img in (('landing_pad', 'pad.png', make_aruco(a.pad_id)),
                                ('decoy_sheet', 'decoy.png', make_decoy())):
        d = os.path.join(models, sub_dir, 'materials', 'textures')
        os.makedirs(d, exist_ok=True)
        cv2.imwrite(os.path.join(d, fname), img)
    print(f'Wrote pad.png (ArUco id {a.pad_id}) and decoy.png')
    print(f'Wrote qr.png ("{a.digits}") and aruco.png (id {a.aruco_id}) to {os.path.abspath(a.out)}')
