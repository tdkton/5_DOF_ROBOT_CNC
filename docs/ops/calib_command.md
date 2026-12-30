# calib: nap / nha / test mui khoan (huong dan go lenh)
Date 2026-12-20 | Src: PC_Code/calibration/*.py (read code, sim run) | Confidence: sim OK; real hardware NOT run, ALIGN/TURNS/JOG/chieu thuan unverified.

## 1. Mo cua so lenh
PowerShell (hoac Terminal VS Code), vao thu muc code:
```
cd D:\2_Work\1.project\02.5DOF_RobotCNC\PC_Code
```
Hai cach goi giong het nhau:
```
calib.bat <quy_dao> <che_do> [tuy chon]
.\.venv\Scripts\python.exe calibration\calib.py <quy_dao> <che_do> [tuy chon]
```
(trong PowerShell go `.\calib.bat ...`). Mac dinh la GIA LAP. Chi khi them `--real --confirm-home` moi noi PLC that.

## 2. Hai tham so bat buoc
| quy_dao | lam gi |
|---|---|
| `nap` | chi nap: ALIGN, xoay thuan `load_turns` cua lo do (G1 6,8; G2-G3 6,5): vong nguyen + phan le bang ALIGN |
| `nha` | chi nha: ALIGN ve goc luc nap, xoay nguoc siet + 0,5 lam tron len (G1 8; G2-G3 7) |
| `nap_nha` | nap roi nha, khong quay thu |
| `nap_test_nha` | nap -> quay thu o home (JOG thuan 100 v/ph, 50 vong, dung o goc bat ky) -> nha. Kiem ALIGN luc nha co ve dung goc luc nap |

| che_do | lam gi |
|---|---|
| `confirm` (mac dinh) | dung o tung diem W1..W4, cho lenh, duoc nhich x/y/z, read, luu diem |
| `no_confirm` | chay lien tuc het quy dao, khong dung o diem, khong nhich duoc |

So vong / toc do lay tu `PC_Code/config.yaml` muc `tool_change` (load_turns, rpm); so vong tung lo doi o tab Thu nap/nha.

## 3. Tuy chon
| tuy chon | y nghia | mac dinh |
|---|---|---|
| `--slot N` | lo ga 1..4 | 2 (G2) |
| `--override X` | toc do robot, khong qua `override_max` trong config.ini | 0.25 |
| `--mouth-z MM` | do cao mieng lo that | config.yaml `mouth_z_mm` (130) |
| `--preview` | chi lap quy dao, ghi cho tab XEM TRUOC cua GUI, roi thoat (khong noi PLC) | tat |
| `--gui-preview` | (GUI tu them khi bat Xem truoc) truoc MOI lan doi diem: ghi quy dao cho tab XEM TRUOC, cho `yes`; `KHONG` = khong di, dung tai cho; lenh khac bi bo qua; `THOAT` = dung. Nhich x/y/z khong hoi | tat |
| `--real` | noi PLC that (192.168.250.52) | gia lap |
| `--confirm-home` | gui CONFIRM goc (robot dang o goc that); khong co thi PLC phai san D325 = 3 | |
| `--yes` | bo cau hoi `yes` luc bat dau (chi voi `--real`) | hoi 1 lan |
| `--spin-rpm N` / `--spin-revs N` | chi `nap_test_nha`: toc do / so vong quay thu | 100 / 50 |

## 4. Vi du
Xem truoc (khong noi PLC):
```
calib.bat nap_test_nha confirm --preview
```
Gia lap:
```
calib.bat nap confirm
calib.bat nap_nha no_confirm
```
THAT, tung doan, co nhich (chuan bi lo G2 giu mui can nap, dau kep trong):
```
calib.bat nap confirm --real --confirm-home --override 0.35
```
THAT, chi nha, lien tuc, khong hoi:
```
calib.bat nha no_confirm --real --confirm-home --override 0.35 --yes
```
THAT, nap -> test -> nha lien tuc:
```
calib.bat nap_test_nha no_confirm --real --confirm-home --override 0.35 --yes
```
Cac file ngan (cung tac dung, chi them tuy chon): `calibration\nap_tung_doan.py`, `nha_tung_doan.py`, `nap_lien_tuc.py`, `nha_lien_tuc.py`.

## 5. Lenh go khi dang chay
Che do `confirm`, tai moi diem (go roi Enter; chu hoa / thuong deu duoc):
| lenh | tac dung |
|---|---|
| `x+2`, `y-0.5`, `z-1` | nhich theo duong thang, don vi mm, moi lenh 0,2..50 mm. Tong lech so voi diem ke hoach toi da 200 mm (`jog.max_total_offset_mm`). Co the go nhieu lan |
| `read` | in vi tri that cua mui dao va lech so voi ke hoach |
| `TIEP TUC` hoac `TT` | LUU vi tri hien tai cho diem nay roi di diem ke tiep (X/Y giu nguyen, chi doi z) |
| (diem ke khong lap duoc, hoac `KHONG`) | dung tai diem, CHUA luu, khong bo chuoi; nhich lai roi thu tiep (ca khi khong co `--gui-preview`) |
| `XUONG` | bat buoc de vao lo (tu W2 xuong W3); `TT` bi tu choi o buoc nay. Tai W3 khong cho nhich -Z |
| `VE HOME` | len thang ra khoi ga roi ve home |
Giua nap va nha (`nap_nha`, `nap_test_nha`): go `TT` de sang buoc ke. O buoc test: `TT` quay thu, `QUAY <so vong>` doi so vong, `BO QUA` bo qua.

## 6. Thoat ngay (ca hai che do, ke ca khi dang chay)
Go `THOAT` roi Enter (cung duoc: `EXIT`, `Q`, `STOP`, `S`, `HUY`), hoac bam `Esc`.
- Gui STOP cho spindle va 4 truc, khong di chuyen them.
- KHONG gui RESET, KHONG ve home, KHONG nha khoa D520 (khoa nay = 1 neu dang trong lo).
- Co the can RESET (`tools\plc_reset.py`) truoc lan chay sau hay khong: chua kiem tren may that.
- E-stop cung van la cach dung chinh.

## 7. Ket qua
- Che do `confirm`: moi buoc nap / nha ghi `PC_Code\calibration\results\calib_G<k>_<load|unload>_<gio>.json` (diem ke hoach, diem do, `hole_offset_mm` de xuat). Script KHONG tu sua `config.yaml`: nhap so de xuat vao config bang tay.
- `no_confirm` voi `nap_nha` / `nap_test_nha`: cuoi in bang goc spindle va `DAT` / `KHONG DAT` (ALIGN luc nha phai ve dung goc luc nap, dung sai `align_tol_deg` = 1 do).
- Sau moi buoc spindle script in goc `D507` (0..9999 = 1 vong) va sai so `D506`.

- Chay that xong in `MUI DANG GAN: ...`; GUI doc dong nay de cap nhat o "Mui dang gan". Dung giua chung = khong ro, GUI khoa chay that toi khi chon lai tay.

## 8. Truoc khi chay THAT
1. CPU RUN; M100 = 1 (M110, M111, M116 da ep 1 tay vi `IO_MAP` rong). Neu khong script se bao `KHONG chay: M100 = 0`.
2. Dong GX monitor va moi chuong trinh khac dang noi PLC (PLC chi cho 1 ket noi MC).
3. Robot o HOME; dau kep trong khi nap, co mui khi nha; lo ga dung trang thai.
4. Tay tren E-stop, che chan, khong ai o gan ga.
5. Chua kiem tren may that: ALIGN / TURNS / JOG, chieu thuan = siet ren, nha ren la suy luan doi xung, tier D tai G2 (Pr.12/13), `chuck_len_mm = 30` (gia dinh, chua do).
6. Override 0.35 nho hon `override_max` 0.45 nhung moi lan chay that truoc do deu 0.25.
