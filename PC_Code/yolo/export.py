"""Xuat model sang ONNX de chuong trinh dieu khien (khong co torch) dung qua robot/cam2/yolo.py.

    .venv_yolo\\Scripts\\python.exe yolo\\export.py [--model yolo\\models\\phoi.pt] [--imgsz 640]
"""
import argparse
import shutil

import common as C


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', default=str(C.BEST))
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--out', default=str(C.ONNX))
    a = ap.parse_args()
    from ultralytics import YOLO
    f = YOLO(a.model).export(format='onnx', imgsz=a.imgsz, simplify=True, dynamic=False)
    out = C.Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    if C.Path(f).resolve() != out.resolve():
        shutil.copy2(f, out)
    import onnxruntime as ort
    s = ort.InferenceSession(str(out), providers=['CPUExecutionProvider'])
    print('ONNX:', out)
    print('  vao :', [(i.name, i.shape) for i in s.get_inputs()])
    print('  ra  :', [(o.name, o.shape) for o in s.get_outputs()])
    print('  lop :', s.get_modelmeta().custom_metadata_map.get('names'))


if __name__ == '__main__':
    main()
