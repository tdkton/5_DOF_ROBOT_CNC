"""Phien test toc do spindle (mui khoan): MOT luong giu ket noi MC + heartbeat suot luc spindle quay.

    s = SpindleSession(open_link)      # open_link() -> (link, close_fn); link = plc_job.Link (that hoac gia lap)
    s.start()                          # thread: noi PLC -> configure -> vong lap beat + status
    s.request_run(1500)                # v/ph; 0 < rpm <= spindle.max_rpm (config.yaml). Dang quay thi DUNG roi chay lai (khong doi toc do khi dang JOG)
    s.request_stop()                   # STOP spindle, cho dung, roi NGAT ket noi
    s.snapshot()                       # dict trang thai moi nhat (doc tu thread GUI)

Vi sao la 1 luong giu ket noi: PLC dung spindle khi PC mat heartbeat (WHY 3) va PLC chi cho 1 ket noi MC, nen KHONG mo / dong ket noi moi lan bam.
Moi lenh di qua plc_link.spindle_link.Spindle (D500..D533 -> 08_P_SPINDLE): PLC van kiem M100, heartbeat, WHY. Khong dieu khien Y jog / Cd.17 truc tiep.
Chi dung duoc khi 08_P_SPINDLE da nap + RUN va servo da Servo ON (chua co trong PLC, xem docs/22). Chua thu tren thiet bi that.
"""
import queue
import threading

import qd75_defs as d
import qd75_trajectory as qt
from plc_job import Cancelled
from robot import yaml_cfg
from spindle_link import Spindle, SpindleError, SpindleRejected


class SpindleSession(threading.Thread):
    def __init__(self, open_link, cfg=None, tick=0.1):
        super().__init__(daemon=True, name='SpindleSession')
        self.open_link = open_link
        self.cfg = cfg or yaml_cfg.load()
        self.tick = float(tick)
        self.q = queue.Queue()
        self.cancel = threading.Event()
        self.lock = threading.Lock()
        self._snap = dict(connected=False, done=False, state=None, state_txt='', angle=None, why=0, why_txt='', rpm=0.0,
                          plc_units_s=None, servo=None, servo_txt='', need_align=False, msg='Chưa nối.', error=None, rejected=None, stopped_ok=None)

    # ---- phia GUI ----
    def snapshot(self):
        with self.lock:
            return dict(self._snap)

    def request_run(self, rpm):
        self.q.put(('run', float(rpm)))

    def request_stop(self):
        """STOP spindle (huy moi cho dang do), cho dung, roi ngat ket noi."""
        self.cancel.set()
        self.q.put(('stop', None))

    def request_reset(self):
        self.q.put(('reset', None))

    def _set(self, **kw):
        with self.lock:
            self._snap.update(kw)

    # ---- luong ----
    def run(self):
        link = close = sp = None
        spinning = False                     # da gui RUN thanh cong va chua xac nhan dung
        try:
            try:
                link, close = self.open_link()
                link.cancel = self.cancel
                sp = Spindle(link, self.cfg)
                link.start()
                sp.configure()
                link.wait(0.2)
            except Exception as e:           # noqa: BLE001
                self._set(error=f'Không nối / cấu hình được PLC: {e}', msg='Lỗi nối PLC.')
                return
            self._set(connected=True, msg='Đã nối PLC, spindle dừng.')
            end = False
            while not end:
                try:
                    link.check_cancel()
                    try:
                        cmd, arg = self.q.get_nowait()
                    except queue.Empty:
                        cmd, arg = None, None
                    if cmd == 'run':
                        spinning = self._do_run(sp, link, arg, spinning)
                    elif cmd == 'reset':
                        sp.reset()
                        self._set(msg='Đã RESET lỗi spindle.', error=None, rejected=None)
                        end = True
                    elif cmd == 'stop':
                        end = True
                    if not end:
                        link.beat()
                        self._poll(sp, link)
                        link.sleep(self.tick)
                except Cancelled:
                    end = True               # request_stop: thoat vong, dung o khoi finally
                except SpindleRejected as e:
                    self._set(rejected=e.why, error=str(e))
                except (SpindleError, TimeoutError) as e:
                    self._set(error=str(e))
                    end = True
        except Exception as e:               # noqa: BLE001
            self._set(error=f'Lỗi không lường trước: {e!r}')
        finally:
            self._teardown(sp, link, close, spinning)

    def _do_run(self, sp, link, rpm, spinning):
        sc = self.cfg.spindle
        if not (0.0 < rpm <= sc.max_rpm):
            self._set(rejected=-1, error=f'Tốc độ {rpm:g} v/ph ngoài (0, {sc.max_rpm:g}] (spindle.max_rpm): PC không gửi.')
            return spinning
        if sp.status()['state'] in (1, 2):
            sp.stop(wait=True)               # khong doi toc do khi dang JOG (Cd.17 chua kiem): dung roi chay lai
        sp.run(rpm)
        self._set(rpm=rpm, rejected=None, error=None, msg=f'Đã gửi lệnh quay {rpm:g} v/ph.')
        return True

    def _poll(self, sp, link):
        st = sp.status()
        w = link.rd(d.SP_D_SPEED, 2)
        self._set(state=st['state'], state_txt=d.SP_STATE.get(st['state'], '?'), angle=st['angle'], why=st['why'],
                  why_txt=d.SP_WHY.get(st['why'], '?') if st['why'] else '', plc_units_s=qt._words_dint(w[0], w[1]),
                  servo=st['servo'], need_align=st['need_align'], servo_txt=d.SP_MD26.get(st['servo'], f'Md.26 = {st["servo"]}'))

    def _teardown(self, sp, link, close, spinning):
        stopped = None
        if sp is not None and link is not None:
            link.cancel = None               # de sp.stop() cho duoc (khong bi Cancelled)
            try:
                sp.stop(wait=True, timeout=15.0)
                st = sp.status()
                stopped = st['state'] == 0
                self._set(state=st['state'], state_txt=d.SP_STATE.get(st['state'], '?'))
            except Exception as e:           # noqa: BLE001
                stopped = False
                self._set(error=f'KHÔNG xác nhận được spindle đã dừng ({e}). Dùng nút dừng khẩn / ngắt nguồn servo.')
        if close is not None:
            try:
                close()
            except Exception:                # noqa: BLE001
                pass
        msg = {True: 'Spindle đã dừng. Đã ngắt kết nối PLC.', None: 'Đã ngắt.', False: 'KHÔNG xác nhận dừng: xem lỗi.'}[stopped]
        self._set(connected=False, done=True, stopped_ok=stopped, rpm=0.0 if stopped else self._snap['rpm'], msg=msg)
