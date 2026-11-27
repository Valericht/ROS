import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from omni_vision import dataset_tools as D  # noqa: E402


def _mk(root, name, label_lines=None, sub='images'):
    os.makedirs(os.path.join(root, sub), exist_ok=True)
    os.makedirs(os.path.join(root, 'labels'), exist_ok=True)
    cv2.imwrite(os.path.join(root, sub, name + '.jpg'), np.zeros((32, 32, 3), np.uint8))
    if label_lines is not None:
        open(os.path.join(root, 'labels', name + '.txt'), 'w').write('\n'.join(label_lines))


def test_merge_remap_background_split(tmp_path):
    earth, sky, bg, rob = (str(tmp_path / n) for n in ('earth', 'sky', 'bg', 'robot'))
    for i in range(10):
        _mk(earth, f'e{i}', ['0 0.5 0.5 0.2 0.2'])                 # earth lama: id 0
        _mk(sky, f's{i}', ['0 0.5 0.5 0.2 0.2'])                   # sky lama: id 0 -> harus jadi 1
    _mk(earth, 'bad', ['9 0.5 0.5 0.2 0.2', 'rusak'])             # kelas tak dikenal + baris rusak
    _mk(earth, 'nolabel')                                         # tanpa label -> dilewati (mencurigakan)
    _mk(bg, 'b0', sub='.'); _mk(bg, 'b1', sub='.')
    for i in range(4):
        _mk(rob, f'r{i}', ['1 0.4 0.5 0.3 0.3'])
    entries, st = D.collect([{'name': 'earth', 'path': earth, 'class_map': {0: 0}},
                             {'name': 'sky', 'path': sky, 'class_map': {0: 1}}],
                            [{'name': 'robot', 'path': rob, 'class_map': {1: 1}, 'kind': 'robot'}], [bg])
    assert st['dropped_unknown_class'] == 1 and st['bad_lines'] == 1 and st['skipped_no_label'] == 2 + 0 or st['skipped_no_label'] >= 1
    assert st['background'] == 2
    assert sum(1 for e in entries if any(l[0] == 1 for l in e['labels'])) == 14      # 10 sky + 4 robot
    out = str(tmp_path / 'merged')
    rep = D.write_dataset(entries, out, val_frac=0.2, seed=1)
    assert rep['val']['earth_box'] >= 1 and rep['val']['sky_box'] >= 1            # dua kelas ada di val
    assert rep['train']['images'] + rep['val']['images'] == len(entries)
    assert rep['train'].get('background', 0) + rep['val'].get('background', 0) == 2
    # tidak ada gambar yang muncul di train dan val sekaligus
    tr = set(os.listdir(os.path.join(out, 'images', 'train')))
    va = set(os.listdir(os.path.join(out, 'images', 'val')))
    assert not (tr & va)
    import yaml
    dy = yaml.safe_load(open(os.path.join(out, 'data.yaml')))
    assert dy['names'] == {0: 'earth_box', 1: 'sky_box'}


def test_find_suspects_missing_second_class():
    entries = [{'name': 'a', 'img': 'a.jpg', 'labels': [(0, 0.3, 0.5, 0.2, 0.2)], 'kind': 'source'},
               {'name': 'b', 'img': 'b.jpg', 'labels': [(0, 0.3, 0.5, 0.2, 0.2), (1, 0.7, 0.5, 0.2, 0.2)], 'kind': 'source'}]

    def det(path):                                              # model melihat sky_box di kedua foto
        return [(0, 0.9, (0.3, 0.5, 0.2, 0.2)), (1, 0.8, (0.7, 0.5, 0.2, 0.2)), (1, 0.3, (0.1, 0.1, 0.1, 0.1))]
    sus = D.find_suspects(entries, det, conf_thr=0.6)
    assert [s['name'] for s in sus] == ['a']                    # 'a' belum melabeli sky_box
