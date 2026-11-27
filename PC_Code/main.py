"""Mo phong robot 4 bac tu do (4 dong co) + spindle chay rieng, voi mo hinh CAD that (PyVista + Qt, render bang GPU).

Chay:
    run.bat                                         (nhap dup tren Windows)
    .venv\\Scripts\\python.exe main.py
    .venv\\Scripts\\python.exe main.py --screenshot anh.png   (chup cua so roi thoat)

Khi doi [cad_model] step_file trong config.ini, hoac file STEP duoc xuat lai, chuong trinh tu
chuyen doi mesh + do lai kich thuoc khau (tools/build_cad_assets.py) truoc khi mo cua so.
"""
import argparse
import os
import sys

os.environ.setdefault('QT_API', 'pyside6')

from qtpy import QtCore, QtWidgets  # noqa: E402

from gui.main_window import MainWindow  # noqa: E402
from robot import config  # noqa: E402


def ensure_assets(app):
    """Chuyen doi lai CAD neu mesh khong khop file STEP trong config.ini."""
    cfg = config.load()
    if not cfg.assets_stale():
        return cfg
    from tools.build_cad_assets import build
    msg = QtWidgets.QLabel(f'Dang chuyen doi CAD tu\n{cfg.step_file}\n(khoang 1 phut, chi lam khi doi file)...')
    msg.setWindowTitle('Chuyen doi CAD')
    msg.setMargin(24)
    msg.show()
    app.processEvents()
    try:
        build()
    finally:
        msg.close()
    return config.load()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--screenshot', metavar='FILE', help='chup toan bo cua so roi thoat')
    ap.add_argument('--auto-random', type=int, metavar='N', help='mo san: chay N diem PTP ngau nhien qua PLC gia lap roi tu phat')
    ap.add_argument('--auto-seq', metavar='CHUOI', help='mo san: chay chuoi J / P / L / H qua PLC gia lap roi tu phat, vd. "H 142,220,80" (trai tim)')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--variant', choices=['st', 'il'], default='st', help='chuong trinh PLC chay trong gia lap')
    ap.add_argument('--line', action='store_true', help='--auto-random: cac diem noi nhau bang duong thang')
    ap.add_argument('--ovr', type=int, default=40, help='%% toc do (mac dinh 40)')
    args = ap.parse_args()

    app = QtWidgets.QApplication(sys.argv)
    win = MainWindow(ensure_assets(app))
    win.show()
    win.show_drive_window()                          # cua so thong so truyen dong (QD75 -> driver -> hop so)
    win.tile_windows()                               # xep 2 cua so canh nhau vua 1 man hinh
    if args.screenshot:
        def shot():
            win.plotter.render()
            win.grab().save(args.screenshot)             # tu ve cua so -> khong bi cua so khac che
            p = args.screenshot.rsplit('.', 1)
            win.drive_win.grab().save(f'{p[0]}_truyen_dong.{p[1] if len(p) > 1 else "png"}')
            print('da luu', args.screenshot, '|', win.gpu)
            app.quit()
        QtCore.QTimer.singleShot(1500, shot)
    if args.auto_random or args.auto_seq:
        auto_random(win, args)
    sys.exit(app.exec())


def auto_random(win, args):
    """Dieu khien khung 'Mo phong theo xung QD75': chon ngau nhien, chay qua PLC gia lap, xong thi bam phat."""
    ps = win.pulse
    ps.b_plc.parentWidget().setChecked(True)                      # mo khung neu dang thu gon
    ps.cb_kind.setCurrentIndex(ps.cb_kind.findData('seq' if args.auto_seq else 'rand'))
    ps.cb_var.setCurrentIndex(ps.cb_var.findData(args.variant))
    if args.auto_seq:
        ps.ed_pts.setText(args.auto_seq)
    else:
        ps.sp_n.setValue(args.auto_random)
    ps.sp_seed.setValue(args.seed)
    ps.sp_ovr.setValue(args.ovr)
    ps.chk_line.setChecked(args.line)
    state = {'started': False}

    def step():
        if not state['started']:
            state['started'] = True
            ps.b_plc.click()
        elif ps.job is None:
            timer.stop()
            if ps.src == 'plc' and ps.b_play.isEnabled():
                ps.b_play.click()                                  # phat xung (x5)

    timer = QtCore.QTimer(win)
    timer.timeout.connect(step)
    QtCore.QTimer.singleShot(2500, lambda: timer.start(500))       # cho cua so dung xong roi moi chay


if __name__ == '__main__':
    main()
