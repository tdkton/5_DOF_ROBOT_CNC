"""NHA mui khoan, di TUNG DOAN (xac nhan de chay tiep, co nhich x/y/z + read). Tuong duong: calib nha confirm ...  (moi tuy chon cua calib.py deu dung duoc: --slot --override --real --confirm-home --yes --preview)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from calib import main                                        # noqa: E402

if __name__ == '__main__':
    sys.exit(main(['nha', 'confirm'] + sys.argv[1:]))
