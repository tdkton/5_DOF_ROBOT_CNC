"""Chay thu model. KHONG noi PLC.

    .venv_yolo\\Scripts\\python.exe yolo\\predict.py anh.png            (hoac mot thu muc anh)
    .venv_yolo\\Scripts\\python.exe yolo\\predict.py cam2               # xem truc tiep camera 2: q = thoat, s = luu anh goc

Anh ket qua: yolo/runs/predict/. Anh luu bang phim s (dung de gan nhan them): yolo/runs/kho/.
"""
import argparse
import time

import cv2

import common as C


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('source')
    ap.add_argument('--model', default=str(C.BEST))
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--conf', type=float, default=0.5)
    a = ap.parse_args()
    from ultralytics import YOLO
    model = YOLO(a.model)
    kw = dict(imgsz=a.imgsz, conf=a.conf, verbose=False)
    if a.source != 'cam2':
        for r in model.predict(a.source, stream=True, save=True, project=str(C.RUNS), name='predict', exist_ok=True, **kw):
            got = [f'{model.names[int(c)]} {p:.2f}' for c, p in zip(r.boxes.cls, r.boxes.conf)]
            print(C.Path(r.path).name, got or 'khong thay phoi')
        print('Anh ket qua:', C.RUNS / 'predict')
        return
    from robot.cam2 import source as src
    from robot.cam2.config import load_cam2
    live = src.LiveCamera(load_cam2())
    hard = C.RUNS / 'kho'
    try:
        while live.running:
            f, _ = live.latest()
            if f is None:
                time.sleep(0.05)
                continue
            v = model.predict(f, **kw)[0].plot()
            cv2.imshow('YOLO camera 2  (q thoat, s luu anh)', cv2.resize(v, None, fx=0.6, fy=0.6))
            k = cv2.waitKey(30) & 0xFF
            if k == ord('q'):
                break
            if k == ord('s'):
                hard.mkdir(parents=True, exist_ok=True)
                p = hard / f'kho_{time.strftime("%Y%m%d_%H%M%S")}.png'
                cv2.imencode('.png', f)[1].tofile(str(p))
                print('Luu', p)
    finally:
        live.stop()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
