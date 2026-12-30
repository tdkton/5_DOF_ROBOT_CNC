"""Liet ke camera Windows theo DUNG thu tu chi so DirectShow cua cv2. Khong mo camera."""
import ctypes as C
import uuid
from ctypes import wintypes as W


def _guid(s):
    return (C.c_byte * 16).from_buffer_copy(uuid.UUID(s).bytes_le)


class _Variant(C.Structure):
    _fields_ = [('vt', C.c_ushort), ('r', C.c_ushort * 3), ('p', C.c_void_p), ('q', C.c_void_p)]


def _call(obj, i, types, *a):
    """Goi ham thu i trong vtable COM."""
    vt = C.cast(C.cast(obj, C.POINTER(C.c_void_p))[0], C.POINTER(C.c_void_p))
    return C.WINFUNCTYPE(C.c_long, C.c_void_p, *types)(vt[i])(obj, *a)


def devices():
    """[(ten, duong dan USB)] theo DUNG thu tu chi so DirectShow cua cv2. Khong mo camera."""
    ole, au, pp = C.OleDLL('ole32'), C.WinDLL('oleaut32'), C.POINTER(C.c_void_p)
    try:
        ole.CoInitialize(None)
    except OSError:
        pass                                                     # luong nay da khoi tao COM kieu khac
    out, de, en = [], C.c_void_p(), C.c_void_p()
    ole.CoCreateInstance(_guid('62BE5D10-60EB-11d0-BD3B-00A0C911CE86'), None, 1, _guid('29840822-5B84-11D0-BD3B-00A0C911CE86'), C.byref(de))
    r = _call(de, 3, (C.c_void_p, pp, W.DWORD), _guid('860BB310-5D01-11d0-BD3B-00A0C911CE86'), C.byref(en), 0)
    while r == 0:
        m, n, bag, d = C.c_void_p(), W.ULONG(), C.c_void_p(), {}
        if _call(en, 3, (W.ULONG, pp, C.POINTER(W.ULONG)), 1, C.byref(m), C.byref(n)) != 0:
            break
        if _call(m, 9, (C.c_void_p, C.c_void_p, C.c_void_p, pp), None, None, _guid('55272A00-42CB-11CE-8135-00AA004BB851'), C.byref(bag)) == 0:
            for k in ('FriendlyName', 'DevicePath'):
                v = _Variant()
                if _call(bag, 3, (C.c_wchar_p, C.POINTER(_Variant), C.c_void_p), k, C.byref(v), None) == 0 and v.vt == 8:
                    d[k] = C.wstring_at(v.p)
                au.VariantClear(C.byref(v))
            _call(bag, 2, ())
        _call(m, 2, ())
        out.append((d.get('FriendlyName', '?'), d.get('DevicePath', '')))
    if en:
        _call(en, 2, ())
    _call(de, 2, ())
    return out
