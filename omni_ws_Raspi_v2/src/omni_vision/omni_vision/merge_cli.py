"""CLI gabung dataset (R-R10). Contoh:
  ros2 run omni_vision merge_datasets --earth data/earth --sky data/sky --robot data/robot_view \\
      --background data/bg --out data/merged --earth-cls 0 --sky-cls 0
ID kelas lama per sumber dipetakan ke earth_box=0 / sky_box=1."""
import argparse
import csv
import os

from . import dataset_tools as D


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--earth', required=True)
    ap.add_argument('--sky', required=True)
    ap.add_argument('--earth-cls', type=int, default=0, help='ID kelas Earth di dataset lama')
    ap.add_argument('--sky-cls', type=int, default=0, help='ID kelas Sky di dataset lama')
    ap.add_argument('--robot', action='append', default=[], help='foto sudut pandang robot (berlabel, YOLO); ulangi bila banyak')
    ap.add_argument('--robot-earth-cls', type=int, default=0)
    ap.add_argument('--robot-sky-cls', type=int, default=1)
    ap.add_argument('--background', action='append', default=[], help='foto latar tanpa objek')
    ap.add_argument('--exclude-csv', default='', help='CSV kolom `name` gambar yang dibuang (hasil tinjauan audit)')
    ap.add_argument('--keep-unlabeled', action='store_true', help='jadikan gambar tanpa label sebagai latar (hati-hati)')
    ap.add_argument('--val-frac', type=float, default=0.2)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    excl = set()
    if a.exclude_csv:
        excl = {r['name'] for r in csv.DictReader(open(a.exclude_csv))}
    sources = [{'name': 'earth', 'path': a.earth, 'class_map': {a.earth_cls: 0}},
               {'name': 'sky', 'path': a.sky, 'class_map': {a.sky_cls: 1}}]
    robots = [{'name': f'robot{i}', 'path': p, 'kind': 'robot',
               'class_map': {a.robot_earth_cls: 0, a.robot_sky_cls: 1}} for i, p in enumerate(a.robot)]
    entries, st = D.collect(sources, robots, a.background, a.keep_unlabeled, excl)
    rep = D.write_dataset(entries, a.out, a.val_frac, a.seed)
    print('statistik pengumpulan:', st)
    print('laporan:', rep)
    if st.get('skipped_no_label'):
        print(f"PERINGATAN: {st['skipped_no_label']} gambar tanpa label dilewati. Periksa: mungkin objek belum dilabeli "
              '(satu foto memuat dua kelas tetapi hanya satu dilabeli) -> pakai audit atau label ulang.')


if __name__ == '__main__':
    main()
