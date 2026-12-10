#!/usr/bin/env python3
"""
Generate the line-follower track texture (black line on white floor).

Konvensi koordinat:
  - Gambar berukuran N x N piksel memetakan area MAP_SIZE x MAP_SIZE meter.
  - Pusat gambar = origin world (0, 0).
  - Kolom (kanan)  -> +X world
  - Baris (atas)   -> +Y world

Jalur berupa kurva tertutup (Fourier) yang berisi lengkungan lebar,
tikungan tajam, dan S-curve. Script ini juga mencetak pose awal robot
(x, y, yaw) yang tepat berada di atas garis.

Pemakaian:
  python3 generate_track.py [output.png]
"""
import math
import sys
import os

import cv2
import numpy as np

MAP_SIZE = 10.0      # meter (sisi bidang)
N = 4096             # resolusi texture (piksel)
LINE_WIDTH = 0.03    # meter (lebar garis hitam, 3 cm)


def track_xy(t):
    """Kurva tertutup parametrik, t in [0, 2*pi)."""
    x = (3.4 * np.cos(t) + 0.26 * np.cos(2 * t) + 0.063 * np.cos(3 * t)
         + 0.061 * np.sin(2 * t))
    y = (2.6 * np.sin(t) + 0.47 * np.sin(2 * t) + 0.68 * np.sin(3 * t)
         + 0.53 * np.cos(3 * t) + 0.27 * np.cos(2 * t))
    return x, y


def world_to_px(x, y):
    col = (x / MAP_SIZE + 0.5) * N
    row = (0.5 - y / MAP_SIZE) * N
    return col, row


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        here, '..', 'models', 'line_track', 'materials', 'textures', 'track.png')

    t = np.linspace(0, 2 * np.pi, 5000, endpoint=False)
    x, y = track_xy(t)

    # cek radius kelengkungan minimum
    dx, dy = np.gradient(x, t), np.gradient(y, t)
    ddx, ddy = np.gradient(dx, t), np.gradient(dy, t)
    k = np.abs(dx * ddy - dy * ddx) / np.power(dx * dx + dy * dy, 1.5)
    length = np.sum(np.hypot(np.diff(np.append(x, x[0])), np.diff(np.append(y, y[0]))))
    print(f'Panjang jalur        : {length:.2f} m')
    print(f'Radius belok minimum : {1.0 / k.max():.3f} m')

    img = np.full((N, N), 255, np.uint8)
    col, row = world_to_px(x, y)
    pts = np.stack([col, row], axis=1)
    shift = 4  # sub-pixel precision
    pts_i = np.round(pts * (1 << shift)).astype(np.int32).reshape(-1, 1, 2)
    thick = max(1, int(round(LINE_WIDTH / MAP_SIZE * N)))
    cv2.polylines(img, [pts_i], True, 0, thick, cv2.LINE_AA, shift)

    # garis start (strip melintang tipis abu-abu) supaya terlihat di Gazebo
    x0, y0 = track_xy(np.array([0.0]))
    tx, ty = dx[0], dy[0]
    nrm = math.hypot(tx, ty)
    nx, ny = -ty / nrm, tx / nrm
    a = world_to_px(x0[0] + 0.12 * nx, y0[0] + 0.12 * ny)
    b = world_to_px(x0[0] - 0.12 * nx, y0[0] - 0.12 * ny)
    cv2.line(img, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])), 140, thick // 2)

    # bingkai area
    cv2.rectangle(img, (0, 0), (N - 1, N - 1), 0, 8)

    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    cv2.imwrite(out, img)
    yaw = math.atan2(ty, tx)
    print(f'Texture ditulis ke   : {os.path.abspath(out)}')
    print(f'Spawn pose (start)   : x={x0[0]:.3f} y={y0[0]:.3f} yaw={yaw:.3f}')


if __name__ == '__main__':
    main()

