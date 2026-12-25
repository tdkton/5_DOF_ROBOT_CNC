"""Giai doan chuyen dong cua mot Move (de GUI to mau duong di mui khoan; sau nay dung cho mang phase trong preview_io).

PHASES (thu tu hien thi chu thich): ptp, approach, feed, retract, tool, home, line, dwell.
  ptp       PTP di nhanh giua cac diem
  approach  di thang xuong tiep can (toi P_app / ve lai day lo)
  feed      an khoan (feed)
  retract   rut len (thoat phoi / len mat an toan / nang khoi ga)
  tool      di thang xuong / len ga khi thay khoan
  home      ve home
  line      di thang khac (khong xep duoc vao nhom tren)
  dwell     dung / cho (khong co quy dao)

Noi tao move nen gan phase truc tiep (biet chac). classify() chi doan cho move cua planner.hole theo tien to ten
(L<i>.1 PTP, .2 ha tiep can, .2w cho, .3.<k>a ve lai day, .3.<k>b an khoan, .3.<k>c rut thoat phoi, .4 rut len)
va theo kind ('PTP ...' / 'Thang ...' / 'cho').
"""
import re

PHASES = ('ptp', 'approach', 'feed', 'retract', 'tool', 'home', 'line', 'dwell')
_HOLE = re.compile(r'^L\d+\.(\d+)(w)?(?:\.\d+([abc]))?\b')
_TOOL = re.compile(r'^G\d\.(?:(?:nap|nha|thao)\.\d+|rut\b)')   # tool_cycle: G<k>.nap.<i> / G<k>.thao.<i>; drill_run: G<k>.rut


def classify(name, kind, feed=False):
    """-> mot khoa trong PHASES. feed=True: move duoc tao voi feed (an khoan)."""
    kind = str(kind or '')
    if kind == 'cho':
        return 'dwell'
    if feed:
        return 'feed'
    m = _HOLE.match(str(name or ''))
    if m:
        step, wait, sub = m.group(1), m.group(2), m.group(3)
        if wait:
            return 'dwell'
        if step == '1':
            return 'ptp'
        if step == '2':
            return 'approach'
        if step == '3':
            return {'a': 'approach', 'b': 'feed', 'c': 'retract'}.get(sub, 'line')
        if step == '4':
            return 'retract'
    nm = str(name or '')
    if 've home' in nm.lower() or 'về home' in nm.lower():
        return 'home'
    if _TOOL.match(nm) and not kind.startswith('PTP'):
        return 'tool'
    return 'ptp' if kind.startswith('PTP') else 'line'
