"""R-R10: latih satu model Earth+Sky, ekspor ONNX/NCNN (masukan 320), laporkan mAP50 per kelas,
cek foto latar (tidak ada deteksi palsu) dan FPS. Memerlukan `ultralytics` (di PC pelatihan, bukan di Pi).
BELUM dijalankan di lingkungan pengembangan ini (tidak ada GPU/ultralytics/dataset)."""
import argparse
import glob
import os
import time


def bench_fps(detector, image, n: int = 50) -> float:
    detector.detect(image)                               # pemanasan
    t0 = time.perf_counter()
    for _ in range(n):
        detector.detect(image)
    return n / (time.perf_counter() - t0)


def background_false_positives(detector, folder: str, conf: float):
    import cv2
    n, fp = 0, []
    for p in sorted(glob.glob(os.path.join(folder, '*'))):
        img = cv2.imread(p)
        if img is None:
            continue
        n += 1
        if any(d.conf >= conf for d in detector.detect(img)):
            fp.append(p)
    return n, fp


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', required=True, help='data.yaml hasil merge_datasets')
    ap.add_argument('--model', default='yolov8n.pt')
    ap.add_argument('--epochs', type=int, default=120)
    ap.add_argument('--imgsz', type=int, default=320)
    ap.add_argument('--bg-test', default='', help='folder foto latar uji (tanpa objek)')
    ap.add_argument('--conf', type=float, default=0.5)
    ap.add_argument('--project', default='runs_omni')
    a = ap.parse_args(argv)
    from ultralytics import YOLO
    m = YOLO(a.model)
    m.train(data=a.data, epochs=a.epochs, imgsz=a.imgsz, project=a.project, name='boxes', degrees=10.0,
            hsv_v=0.5, scale=0.4, mosaic=1.0)
    res = m.val(data=a.data, imgsz=a.imgsz)
    names = res.names
    print('mAP50 per kelas (val):')
    for i, ap50 in zip(res.box.ap_class_index, res.box.ap50):
        print(f'  {names[int(i)]}: {float(ap50):.3f}')
    print(f'mAP50 rata-rata: {float(res.box.map50):.3f}')
    onnx = m.export(format='onnx', imgsz=a.imgsz, simplify=True)
    m.export(format='ncnn', imgsz=a.imgsz)
    print(f'ONNX: {onnx}')
    if a.bg_test:
        from .box_core import OnnxDetector
        det = OnnxDetector(onnx, a.imgsz, a.conf)
        n, fp = background_false_positives(det, a.bg_test, a.conf)
        print(f'latar: {n} foto, deteksi palsu: {len(fp)} {"(LULUS)" if not fp else fp}')
    print('FPS di Pi 5: jalankan bench_fps pada Pi (target >= 8 fps).')


if __name__ == '__main__':
    main()
