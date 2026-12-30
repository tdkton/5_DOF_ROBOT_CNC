"""Duong dan va ten dung chung cho cac script YOLO (chay bang .venv_yolo)."""
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                                               # PC_Code
DATA, RUNS, WEIGHTS, MODELS = HERE / 'data' / 'phoi', HERE / 'runs', HERE / 'weights', HERE / 'models'
BASE = WEIGHTS / 'yolo26s-seg.pt'                                # ultralytics tu tai ve lan dau
BEST, ONNX = MODELS / 'phoi.pt', MODELS / 'phoi.onnx'
CACHE = HERE / 'cache'                                           # moi cache / tep tam nam cung o voi project (khong ghi ra o C)
CACHE.mkdir(exist_ok=True)
for _k, _v in (('YOLO_CONFIG_DIR', CACHE), ('TORCH_HOME', CACHE / 'torch'), ('MPLCONFIGDIR', CACHE / 'matplotlib'),
               ('XDG_CACHE_HOME', CACHE), ('TEMP', CACHE), ('TMP', CACHE)):
    os.environ[_k] = str(_v)
sys.path.insert(0, str(ROOT))


def read_data(path=None):
    """-> (duong dan data.yaml, noi dung)."""
    import yaml
    p = Path(path) if path else DATA / 'data.yaml'
    if not p.exists():
        sys.exit(f'Chua co {p}. Chay prepare.py truoc.')
    return p, yaml.safe_load(p.read_text(encoding='utf-8'))
