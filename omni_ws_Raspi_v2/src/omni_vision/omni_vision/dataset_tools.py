"""R-R10: gabung dataset Earth + Sky menjadi satu (kelas earth_box=0, sky_box=1). Tanpa ROS.

Langkah: samakan format (YOLO txt) dan ID kelas -> buang label tak dikenal -> tandai gambar mencurigakan
(foto memuat dua kelas tetapi hanya satu dilabeli) -> tambah latar tanpa objek + foto sudut pandang robot ->
pisahkan train/val SETELAH digabung (stratifikasi per kelas) -> tulis data.yaml dan laporan."""
import csv
import hashlib
import json
import os
import random
import shutil
from collections import Counter, defaultdict
from typing import Callable, Dict, List, Optional, Tuple

import yaml

IMG_EXT = {'.jpg', '.jpeg', '.png', '.bmp', '.webp'}
CLASS_NAMES = ['earth_box', 'sky_box']


def _images(root: str) -> List[str]:
    out = []
    for dp, _, fns in os.walk(root):
        for f in fns:
            if os.path.splitext(f)[1].lower() in IMG_EXT:
                out.append(os.path.join(dp, f))
    return sorted(out)


def _label_path(img: str, src_root: str) -> str:
    base = os.path.splitext(img)[0] + '.txt'
    alt = base.replace(os.sep + 'images' + os.sep, os.sep + 'labels' + os.sep)
    return alt if os.path.exists(alt) else base


def read_labels(path: str) -> Tuple[List[Tuple[int, float, float, float, float]], int]:
    """(daftar (cls,cx,cy,w,h), jumlah baris rusak)."""
    items, bad = [], 0
    if not os.path.exists(path):
        return items, 0
    for ln in open(path).read().splitlines():
        p = ln.split()
        if not p:
            continue
        try:
            c = int(float(p[0]))
            v = [float(t) for t in p[1:5]]
            if len(p) < 5 or not all(0.0 <= t <= 1.0 for t in v) or v[2] <= 0 or v[3] <= 0:
                raise ValueError
            items.append((c, *v))
        except ValueError:
            bad += 1
    return items, bad


def collect(sources: List[dict], robot_dirs: List[dict], bg_dirs: List[str], keep_unlabeled: bool = False,
            exclude: Optional[set] = None) -> Tuple[List[dict], dict]:
    """Kumpulkan entri {name, img, labels, kind}. sources: [{name, path, class_map:{old:new}}]."""
    exclude = exclude or set()
    stats = Counter()
    entries: List[dict] = []
    for src in sources + robot_dirs:
        cm = {int(k): int(v) for k, v in src['class_map'].items()}
        for img in _images(src['path']):
            tag = f"{src['name']}__{os.path.basename(img)}"
            if tag in exclude:
                stats['excluded'] += 1
                continue
            labs, bad = read_labels(_label_path(img, src['path']))
            stats['bad_lines'] += bad
            kept = []
            for (c, *box) in labs:
                if c in cm:
                    kept.append((cm[c], *box))
                else:
                    stats['dropped_unknown_class'] += 1
            if not kept:
                if keep_unlabeled:
                    entries.append({'name': tag, 'img': img, 'labels': [], 'kind': 'background'})
                    stats['unlabeled_as_background'] += 1
                else:
                    stats['skipped_no_label'] += 1
                continue
            entries.append({'name': tag, 'img': img, 'labels': kept, 'kind': src.get('kind', 'source')})
    for d in bg_dirs:
        for img in _images(d):
            entries.append({'name': f"bg__{os.path.basename(img)}", 'img': img, 'labels': [], 'kind': 'background'})
            stats['background'] += 1
    # nama unik
    seen = Counter()
    for e in entries:
        seen[e['name']] += 1
        if seen[e['name']] > 1:
            stem, ext = os.path.splitext(e['name'])
            e['name'] = f"{stem}_{seen[e['name']]}{ext}"
    return entries, dict(stats)


def split(entries: List[dict], val_frac: float = 0.2, seed: int = 0) -> Dict[str, str]:
    """Pisah train/val SETELAH digabung. Strata: {earth saja, sky saja, keduanya, latar}. Mengembalikan nama->split."""
    strata = defaultdict(list)
    for e in entries:
        cls = {l[0] for l in e['labels']}
        key = 'both' if cls == {0, 1} else ('earth' if cls == {0} else ('sky' if cls == {1} else 'bg'))
        strata[key].append(e['name'])
    rng = random.Random(seed)
    out = {}
    for key, names in strata.items():
        names = sorted(names)
        rng.shuffle(names)
        nval = max(1, int(round(len(names) * val_frac))) if len(names) >= 2 else 0
        for i, n in enumerate(names):
            out[n] = 'val' if i < nval else 'train'
    return out


def write_dataset(entries: List[dict], out_dir: str, val_frac: float = 0.2, seed: int = 0) -> dict:
    sp = split(entries, val_frac, seed)
    for s in ('train', 'val'):
        os.makedirs(os.path.join(out_dir, 'images', s), exist_ok=True)
        os.makedirs(os.path.join(out_dir, 'labels', s), exist_ok=True)
    per = {'train': Counter(), 'val': Counter()}
    for e in entries:
        s = sp[e['name']]
        dst = os.path.join(out_dir, 'images', s, e['name'])
        shutil.copy2(e['img'], dst)
        with open(os.path.join(out_dir, 'labels', s, os.path.splitext(e['name'])[0] + '.txt'), 'w') as f:
            for (c, cx, cy, w, h) in e['labels']:
                f.write(f'{c} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}\n')
                per[s][CLASS_NAMES[c]] += 1
        per[s]['images'] += 1
        if e['kind'] == 'background':
            per[s]['background'] += 1
        if e['kind'] == 'robot':
            per[s]['robot_view'] += 1
    yaml.safe_dump({'path': os.path.abspath(out_dir), 'train': 'images/train', 'val': 'images/val',
                    'names': {i: n for i, n in enumerate(CLASS_NAMES)}},
                   open(os.path.join(out_dir, 'data.yaml'), 'w'), sort_keys=False)
    rep = {s: dict(c) for s, c in per.items()}
    json.dump(rep, open(os.path.join(out_dir, 'merge_report.json'), 'w'), indent=2)
    return rep


def find_suspects(entries: List[dict], detect_fn: Callable[[str], List[Tuple[int, float, Tuple[float, float, float, float]]]],
                  conf_thr: float = 0.6, iou_thr: float = 0.3) -> List[dict]:
    """Tandai gambar dengan objek terdeteksi (kelas c, conf >= conf_thr) yang tidak punya label kelas c.
    detect_fn(path) -> [(cls, conf, (cx,cy,w,h) ternormalisasi)]. Untuk peninjauan manual / pelabelan-otomatis."""
    def iou_n(a, b):
        ax1, ay1, ax2, ay2 = a[0] - a[2] / 2, a[1] - a[3] / 2, a[0] + a[2] / 2, a[1] + a[3] / 2
        bx1, by1, bx2, by2 = b[0] - b[2] / 2, b[1] - b[3] / 2, b[0] + b[2] / 2, b[1] + b[3] / 2
        iw, ih = max(0, min(ax2, bx2) - max(ax1, bx1)), max(0, min(ay2, by2) - max(ay1, by1))
        inter = iw * ih
        u = a[2] * a[3] + b[2] * b[3] - inter
        return inter / u if u > 0 else 0.0
    sus = []
    for e in entries:
        miss = []
        for (c, conf, box) in detect_fn(e['img']):
            if conf < conf_thr:
                continue
            if not any(l[0] == c and iou_n(l[1:], box) >= iou_thr for l in e['labels']):
                miss.append((c, conf, box))
        if miss:
            sus.append({'name': e['name'], 'img': e['img'], 'missing': miss})
    return sus


def write_suspects_csv(path: str, sus: List[dict]) -> None:
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['name', 'class', 'conf', 'cx', 'cy', 'w', 'h'])
        for s in sus:
            for (c, conf, b) in s['missing']:
                w.writerow([s['name'], CLASS_NAMES[c], f'{conf:.3f}', *[f'{v:.5f}' for v in b]])
