#!/usr/bin/env python3
"""
Pisahkan mesh UTCV (satu STL gabungan) menjadi:
  base.stl         - chassis tanpa roda
  wheel.stl        - satu roda, dipusatkan di sumbu roda (sumbu putar = Y)

Satuan output tetap milimeter (URDF memakai scale 0.001), sama seperti aslinya.
Koordinat mesh asli: sensor bar di -X, roda di +X (x~62 mm), lantai z=0.

  python3 split_utcv_mesh.py <robot.stl> <out_dir>
"""
import struct
import sys
import os
import numpy as np

WHEEL_Y_MIN = 59.0        # |y| > ini dianggap roda (mm)


def load_stl(path):
    data = open(path, 'rb').read()
    n = struct.unpack('<I', data[80:84])[0]
    dt = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    if 84 + n * 50 != len(data):
        raise RuntimeError('Hanya mendukung STL binary')
    return np.frombuffer(data, dtype=dt, count=n, offset=84)['v'].astype(np.float64)


def save_stl(path, tris, name='mesh'):
    tris = tris.astype(np.float32)
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    nrm /= (np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12)
    dt = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    arr = np.zeros(len(tris), dtype=dt)
    arr['n'] = nrm
    arr['v'] = tris
    with open(path, 'wb') as f:
        f.write(name.encode().ljust(80, b'\0'))
        f.write(struct.pack('<I', len(tris)))
        f.write(arr.tobytes())


def main():
    src, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    T = load_stl(src)
    ymin = np.abs(T[:, :, 1]).min(axis=1)
    is_wheel = ymin > WHEEL_Y_MIN
    left = is_wheel & (T[:, :, 1].mean(1) > 0)

    W = T[left]
    v = W.reshape(-1, 3)
    cx = (v[:, 0].min() + v[:, 0].max()) / 2
    cz = (v[:, 2].min() + v[:, 2].max()) / 2
    cy = (v[:, 1].min() + v[:, 1].max()) / 2
    r = (v[:, 2].max() - v[:, 2].min()) / 2
    width = v[:, 1].max() - v[:, 1].min()
    zmin_all = T[:, :, 2].min()

    save_stl(os.path.join(out, 'base.stl'), T[~is_wheel], 'utcv_base')
    save_stl(os.path.join(out, 'wheel.stl'), W - np.array([cx, cy, cz]), 'utcv_wheel')

    print(f'segitiga base={np.sum(~is_wheel)} wheel={len(W)}')
    print(f'pusat roda (mm): x={cx:.2f} y=+-{cy:.2f} z={cz:.2f}')
    print(f'radius roda={r:.2f} mm, lebar={width:.2f} mm, bawah roda z={cz - r:.2f} mm '
          f'(titik terendah mesh z={zmin_all:.2f})')


if __name__ == '__main__':
    main()

