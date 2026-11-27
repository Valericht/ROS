"""R-R5: pembuat peta tetap dari ukuran lapangan (D9: tanpa SLAM). Tanpa ROS.

Pakai: ros2 run omni_nav make_field_map field_spec.yaml <dir_keluaran> [nama]
Keluaran: <nama>.pgm + <nama>.yaml (format map_server, resolusi default 2,5 cm).

Koordinat map: titik (0,0) = sudut kiri-bawah BAGIAN DALAM lapangan; x ke kanan, y ke atas (REP-103 untuk map).
Dinding digambar di LUAR sisi dalam, sehingga tepi dalam tepat pada ukuran terukur (selisih <= setengah piksel).
"""
import math
import os
import sys
from typing import Dict, List, Tuple

import numpy as np
import yaml

OCC = 0        # terisi (hitam)
FREE = 254     # bebas (putih)


def _grid(spec: dict):
    res = float(spec.get('resolution', 0.025))
    W = float(spec['field']['width_m'])      # sumbu x
    L = float(spec['field']['length_m'])     # sumbu y
    t = float(spec.get('wall_thickness_m', 0.05))
    margin = float(spec.get('margin_m', 0.10))
    if margin < t:
        raise ValueError('margin_m harus >= wall_thickness_m')
    ox, oy = -margin, -margin
    cols = int(math.ceil((W + 2 * margin) / res))
    rows = int(math.ceil((L + 2 * margin) / res))
    return res, W, L, t, ox, oy, cols, rows


def _centers(res, ox, oy, cols, rows):
    xs = ox + (np.arange(cols) + 0.5) * res
    ys_up = oy + (np.arange(rows) + 0.5) * res
    ys = ys_up[::-1]                          # baris 0 = y terbesar
    return np.meshgrid(xs, ys)


def _poly_mask(X, Y, pts: List[Tuple[float, float]]) -> np.ndarray:
    """Titik-dalam-poligon (even-odd), vektor."""
    inside = np.zeros(X.shape, dtype=bool)
    n = len(pts)
    j = n - 1
    for i in range(n):
        xi, yi = pts[i]
        xj, yj = pts[j]
        cond = ((yi > Y) != (yj > Y)) & (X < (xj - xi) * (Y - yi) / ((yj - yi) or 1e-12) + xi)
        inside ^= cond
        j = i
    return inside


def _shape_mask(X, Y, sh: dict) -> np.ndarray:
    if 'rect' in sh:                          # {rect: {x, y, w, h}}  (x,y = sudut kiri-bawah)
        r = sh['rect']
        x0, y0, w, h = float(r['x']), float(r['y']), float(r['w']), float(r['h'])
        return (X >= x0) & (X <= x0 + w) & (Y >= y0) & (Y <= y0 + h)
    if 'circle' in sh:                        # {circle: {x, y, r}}
        c = sh['circle']
        return (X - float(c['x'])) ** 2 + (Y - float(c['y'])) ** 2 <= float(c['r']) ** 2
    if 'polygon' in sh:                       # {polygon: [[x,y],...]}
        return _poly_mask(X, Y, [(float(a), float(b)) for a, b in sh['polygon']])
    raise ValueError(f'bentuk tidak dikenal: {list(sh)}')


def render(spec: dict) -> Tuple[np.ndarray, dict]:
    res, W, L, t, ox, oy, cols, rows = _grid(spec)
    X, Y = _centers(res, ox, oy, cols, rows)
    img = np.full((rows, cols), OCC, dtype=np.uint8)
    # bagian dalam lapangan = bebas; di luar (dinding + margin) = terisi
    inside = (X >= 0) & (X <= W) & (Y >= 0) & (Y <= L)
    img[inside] = FREE
    # catatan: margin di luar dinding juga terisi (tidak bisa dijangkau) -> aman
    for sh in spec.get('obstacles', []) or []:
        img[_shape_mask(X, Y, sh) & inside] = OCC
    for sh in spec.get('forbidden_zones', []) or []:
        img[_shape_mask(X, Y, sh) & inside] = OCC
    meta = {'image': None, 'mode': 'trinary', 'resolution': res, 'origin': [ox, oy, 0.0],
            'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25}
    return img, meta


def write_pgm(path: str, img: np.ndarray) -> None:
    with open(path, 'wb') as f:
        f.write(b'P5\n# omni_nav make_field_map\n%d %d\n255\n' % (img.shape[1], img.shape[0]))
        f.write(img.tobytes())


def read_pgm(path: str) -> np.ndarray:
    with open(path, 'rb') as f:
        data = f.read()
    toks, i = [], 0
    while len(toks) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] != b'\n':
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        toks.append(data[i:j])
        i = j
    i += 1
    w, h = int(toks[1]), int(toks[2])
    return np.frombuffer(data[i:i + w * h], dtype=np.uint8).reshape(h, w)


def generate(spec: dict, out_dir: str, name: str = 'field') -> Dict[str, str]:
    os.makedirs(out_dir, exist_ok=True)
    img, meta = render(spec)
    pgm, ymlp = os.path.join(out_dir, f'{name}.pgm'), os.path.join(out_dir, f'{name}.yaml')
    write_pgm(pgm, img)
    meta['image'] = f'{name}.pgm'
    with open(ymlp, 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False)
    return {'pgm': pgm, 'yaml': ymlp}


def main(argv=None):
    argv = argv or sys.argv[1:]
    if len(argv) < 2:
        print('pakai: make_field_map field_spec.yaml <dir_keluaran> [nama]')
        return 2
    spec = yaml.safe_load(open(argv[0]))
    out = generate(spec, argv[1], argv[2] if len(argv) > 2 else 'field')
    print(f"ditulis: {out['pgm']}, {out['yaml']}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
