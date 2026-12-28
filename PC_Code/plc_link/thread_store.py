"""Goc spindle luc siet ren xong, rieng tung mui G1..G4 (siet theo torque dung o goc BAT KY nen lan nha phai can lai DUNG goc nay).

File PC_Code/calibration/thread_angle.json: {"G2": {"state": "ok" | "dang_siet" | "loi", "units": 0..9999, "turns": vong that, "peak_pct", "limit_pct", "time"}}
  khong co muc -> mui nap theo so vong (goc tinh tu config.yaml nhu cu)
  "dang_siet" / "loi" -> khong chac goc: KHONG nha tu dong
Chay gia lap: nap tu file nhung chi ghi trong bo nho (real=False)."""
import json
import os
import time
from pathlib import Path

FILE = Path(__file__).resolve().parents[1] / 'calibration' / 'thread_angle.json'


class ThreadStore:
    def __init__(self, real=False, path=None):
        self.path, self.real = Path(path or FILE), real
        self.err = ''
        self.rec = {}
        try:
            self.rec = json.loads(self.path.read_text(encoding='utf-8'))
            if not isinstance(self.rec, dict):
                raise ValueError('khong phai dict')
        except FileNotFoundError:
            self.rec = {}
        except (OSError, ValueError) as e:                       # file hong: khong duoc am tham coi la "nap theo so vong"
            self.rec, self.err = {}, f'{self.path.name} hong ({e}): khong biet goc luc nap'

    def get(self, k):
        """Muc cua lo k (0..3) hoac None (mui nap theo so vong)."""
        return self.rec.get(f'G{k + 1}')

    def put(self, k, **kw):
        self.rec[f'G{k + 1}'] = dict(kw, time=time.strftime('%Y-%m-%d %H:%M:%S'))
        self._save()

    def start(self, k):
        """Sap siet mui k: dau kep dang trong nen moi muc cu (ke ca mui da thao tay) het gia tri."""
        self.rec = {}
        self.put(k, state='dang_siet')

    def clear(self):
        """Sap nap theo so vong: dau kep trong, goc tinh tu config."""
        if self.rec or self.err:
            self.rec = {}
            self._save()

    def drop(self, k):
        if self.rec.pop(f'G{k + 1}', None) is not None or self.err:
            self._save()

    def _save(self):
        self.err = ''
        if not self.real:
            return
        tmp = self.path.with_suffix('.tmp')
        tmp.write_text(json.dumps(self.rec, indent=1), encoding='utf-8')
        os.replace(tmp, self.path)
