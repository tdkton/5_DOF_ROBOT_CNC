"""ArUco / ChArUco cho camera 2 (cv2 >= 4.7 API: ArucoDetector, CharucoDetector)."""
import numpy as np


def _cv2():
    import cv2
    return cv2


def get_dict(name='DICT_4X4_50'):
    cv2 = _cv2()
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))


def gray(img):
    cv2 = _cv2()
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def detect(img, dict_name='DICT_4X4_50'):
    """-> {id: (u, v)} tam marker (giao 2 duong cheo, dung ca khi nhin xien), goc tinh duoi-pixel."""
    cv2 = _cv2()
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det = cv2.aruco.ArucoDetector(get_dict(dict_name), p)
    corners, ids, _ = det.detectMarkers(gray(img))
    out = {}
    if ids is None:
        return out
    for c, i in zip(corners, ids.ravel()):
        a, b, cc, d = c.reshape(4, 2).astype(float)
        out[int(i)] = tuple(_intersect(a, cc, b, d))
    return out


def _intersect(p1, p2, p3, p4):
    """Giao duong p1-p2 voi p3-p4."""
    d1, d2 = p2 - p1, p4 - p3
    M = np.array([d1, -d2]).T
    try:
        s = np.linalg.solve(M, p3 - p1)[0]
    except np.linalg.LinAlgError:
        return (p1 + p2 + p3 + p4) / 4
    return p1 + s * d1


def make_sheet(ids, marker_mm=30.0, dpi=300, cols=4, gap_mm=25.0, dict_name='DICT_4X4_50'):
    """To in marker (anh xam): moi marker co dau + tai tam va so id ben duoi. In 100% (khong 'fit to page'), do lai canh."""
    cv2 = _cv2()
    px = dpi / 25.4
    m, g = int(round(marker_mm * px)), int(round(gap_mm * px))
    rows = (len(ids) + cols - 1) // cols
    W, H = cols * (m + g) + g, rows * (m + g + int(8 * px)) + g
    img = np.full((H, W), 255, np.uint8)
    d = get_dict(dict_name)
    for k, i in enumerate(ids):
        r, c = divmod(k, cols)
        x0, y0 = g + c * (m + g), g + r * (m + g + int(8 * px))
        img[y0:y0 + m, x0:x0 + m] = cv2.aruco.generateImageMarker(d, int(i), m)
        cx, cy, L = x0 + m // 2, y0 + m // 2, int(3 * px)
        cv2.line(img, (cx - L, cy), (cx + L, cy), 128, 1)
        cv2.line(img, (cx, cy - L), (cx, cy + L), 128, 1)
        cv2.putText(img, f'id {i}  ({marker_mm:g} mm)', (x0, y0 + m + int(5 * px)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, 0, 2)
    return img


def charuco_board(ch, dict_name='DICT_4X4_50'):
    cv2 = _cv2()
    return cv2.aruco.CharucoBoard((int(ch['squares_x']), int(ch['squares_y'])), float(ch['square_mm']), float(ch['marker_mm']),
                                  get_dict(dict_name))


def charuco_image(ch, dpi=300, dict_name='DICT_4X4_50'):
    px = dpi / 25.4
    size = (int(ch['squares_x'] * ch['square_mm'] * px), int(ch['squares_y'] * ch['square_mm'] * px))
    return charuco_board(ch, dict_name).generateImage(size, marginSize=int(10 * px))
