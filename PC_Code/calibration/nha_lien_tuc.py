"""NHA mui khoan, di LIEN TUC (khong xac nhan). Tuong duong: calib nha no_confirm ...  (moi tuy chon cua calib.py deu dung duoc: --slot --override --real --confirm-home --yes --preview)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from calib import main                                        # noqa: E402

if __name__ == '__main__':
    sys.exit(main(['nha', 'no_confirm'] + sys.argv[1:]))
