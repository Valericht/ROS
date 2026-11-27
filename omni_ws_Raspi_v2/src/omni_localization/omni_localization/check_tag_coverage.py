"""R-R7: periksa aturan penempatan tag: minimal satu tag terlihat di sepanjang rute (celah <= max_gap_m).

Pakai: ros2 run omni_localization check_tag_coverage tag_map.yaml route.yaml
route.yaml: {route: [[x,y],[x,y],...]}  atau {search_points: [{x,y},...]} dipakai berurutan."""
import sys

import yaml

from .tag_math import coverage_gaps


def load_route(d: dict):
    if 'route' in d:
        return [(float(a), float(b)) for a, b in d['route']]
    if 'search_points' in d:
        return [(float(p['x']), float(p['y'])) for p in d['search_points']]
    raise ValueError('route.yaml butuh kunci route atau search_points')


def main(argv=None):
    argv = argv or sys.argv[1:]
    if len(argv) < 2:
        print('pakai: check_tag_coverage tag_map.yaml route.yaml')
        return 2
    tm = yaml.safe_load(open(argv[0]))
    rt = yaml.safe_load(open(argv[1]))
    cfg = tm.get('coverage', {})
    max_gap = float(cfg.get('max_gap_m', 1.5))
    gaps = coverage_gaps(load_route(rt), tm['tags'], float(cfg.get('max_tag_range', 2.5)),
                         float(cfg.get('max_view_angle_deg', 60.0)))
    bad = [g for g in gaps if g[2] > max_gap]
    for s0, s1, L in gaps:
        print(f'celah tanpa tag: s={s0:.2f}..{s1:.2f} m (panjang {L:.2f} m){"  <-- MELEBIHI" if L > max_gap else ""}')
    print('OK: penempatan tag memenuhi aturan' if not bad else f'GAGAL: {len(bad)} celah > {max_gap} m')
    return 0 if not bad else 1


if __name__ == '__main__':
    raise SystemExit(main())
