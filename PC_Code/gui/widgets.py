"""Tien ich Qt dung chung cho cac cua so: nhom thu gon duoc, nut "?" hien giai thich, luu cai dat."""
from qtpy import QtCore, QtWidgets


def settings():
    return QtCore.QSettings('RobotCNC', 'RobotSim')


def load_set(key, default=()):
    """Doc tap hop chuoi da luu (chuoi cach nhau bang dau phay)."""
    try:
        v = settings().value(key, None)
    except Exception:
        v = None
    if v is None:
        return set(default)
    return {s for s in str(v).split(',') if s}


def save_set(key, items):
    try:
        settings().setValue(key, ','.join(sorted(items)))
    except Exception:
        pass


def collapsible(box, expanded=True, on_toggle=None, key=None):
    """Bien QGroupBox thanh nhom thu gon duoc: bo tick o tieu de -> an noi dung, chi con thanh tieu de.
    key: luu trang thai (mo / dong) giua cac lan chay."""
    if key is not None and key in load_set('collapsed_groups', ()):
        expanded = False

    def apply(on):
        for w in box.findChildren(QtWidgets.QWidget, options=QtCore.Qt.FindDirectChildrenOnly):
            w.setVisible(on and (not w.property('helpTarget') or bool(w.property('helpShown'))))
        if on_toggle:
            on_toggle(on)

    def toggled(on):
        apply(on)
        if key is not None:
            s = load_set('collapsed_groups', ())
            (s.discard if on else s.add)(key)
            save_set('collapsed_groups', s)

    box.setCheckable(True)
    box.setChecked(expanded)
    box.toggled.connect(toggled)
    box.setToolTip('Bỏ chọn ô ở tiêu đề để thu gọn nhóm này')
    if not expanded:
        apply(False)
    return box


def help_button(target):
    """Nut "?" nho: bam de hien / an widget giai thich `target` (mac dinh an)."""
    b = QtWidgets.QToolButton()
    b.setText('?')
    b.setCheckable(True)
    b.setAutoRaise(True)
    b.setFixedSize(20, 20)
    b.setToolTip('Bấm để xem giải thích')
    target.setProperty('helpTarget', True)
    target.setProperty('helpShown', False)
    target.setVisible(False)

    def toggled(on):
        target.setProperty('helpShown', bool(on))
        target.setVisible(on)
    b.toggled.connect(toggled)
    return b
