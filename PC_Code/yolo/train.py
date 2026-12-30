"""Train YOLO26s-seg nhan dien phoi (2 lop: plywood, pvc_foam).

    .venv_yolo\\Scripts\\python.exe yolo\\train.py                 # train moi
    .venv_yolo\\Scripts\\python.exe yolo\\train.py --resume        # chay tiep lan bi ngat
    ... --batch 4 (nhanh hon, neu du bo nho GPU)   --imgsz 960 (vien min hon, cham hon)   --name lan2

Ket qua: yolo/runs/<ten>/ ; model tot nhat duoc chep vao yolo/models/phoi.pt.
"""
import argparse
import shutil

import common as C

# Lam day du lieu LUC TRAIN (chi tap train). Hai lop khac nhau chu yeu o MAU -> doi mau rat it, khong doi sang xam.
AUG = dict(hsv_h=0.005, hsv_s=0.25, hsv_v=0.3,                   # lech mau nhe, sang toi vua
           degrees=180.0, translate=0.1, scale=0.3,              # camera nhin thang tu tren xuong -> xoay goc nao cung hop le
           fliplr=0.5, flipud=0.5, shear=0.0, perspective=0.0,
           mosaic=1.0, close_mosaic=15, copy_paste=0.2, mixup=0.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', default=None)
    ap.add_argument('--model', default=str(C.BASE))
    ap.add_argument('--epochs', type=int, default=150)
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--batch', type=int, default=2)              # RTX 3050 4 GB; thu 4 neu muon nhanh hon
    ap.add_argument('--device', default=None, help='0 = GPU, cpu')
    ap.add_argument('--name', default='phoi')
    ap.add_argument('--resume', action='store_true')
    a = ap.parse_args()
    import torch
    from ultralytics import YOLO
    dev = a.device or ('0' if torch.cuda.is_available() else 'cpu')
    if dev == 'cpu':
        print('CANH BAO: khong thay GPU, train bang CPU se rat cham.')
    if a.resume:
        lasts = sorted(C.RUNS.glob(f'{a.name}*/weights/last.pt'), key=lambda p: p.stat().st_mtime)   # lan moi nhat (phoi, phoi2, ...)
        if not lasts:
            raise SystemExit(f'Khong co lan train nao ten {a.name} de chay tiep.')
        last = lasts[-1]
        model = YOLO(str(last))
        model.train(resume=True)
    else:
        data, _ = C.read_data(a.data)
        C.WEIGHTS.mkdir(exist_ok=True)
        model = YOLO(a.model)
        model.train(data=str(data), epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, device=dev, workers=2, patience=40,
                    project=str(C.RUNS), name=a.name, exist_ok=False, plots=True, **AUG)
    best = C.Path(model.trainer.best)
    C.MODELS.mkdir(exist_ok=True)
    shutil.copy2(best, C.BEST)
    print(f'Model tot nhat: {best}\nDa chep vao {C.BEST}. Tiep: evaluate.py, roi export.py')


if __name__ == '__main__':
    main()
