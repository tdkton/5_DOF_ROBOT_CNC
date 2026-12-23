"""Camera 2 (nhin thang xuong vung khoan): hieu chuan pixel -> toa do robot, chinh tay (xoay z, dich x y), diem khoan + mui + do sau,
nhan dien vat lieu. Tai lieu: docs/vision/camera2.md (Claude), docs/vision/camera2_huong_dan.md (nguoi van hanh).

    config.py     doc PC_Code/cam2_config.yaml + PC_Code/drill_materials.yaml
    model.py      CameraModel: K, meo, R t, bu affine du, trim; pixel <-> robot tren mat phang z
    markers.py    ArUco / ChArUco: tim tam marker, in to marker
    calibrate.py  noi tham (ChArUco), ngoai tham tu cac cap (pixel, diem robot cham), kiem tra, troi camera
    drill.py      DrillPoint, thong so khoan theo mui + vat lieu, file job
    material.py   nhan dien vat lieu (mau Lab + van be mat), chua kiem tren anh that
    source.py     nguon anh: camera that (cv2), file, anh gia lap
"""
