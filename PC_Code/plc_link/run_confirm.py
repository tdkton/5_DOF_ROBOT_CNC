"""Cau hoi xac nhan chay THAT dung chung cho moi CLI (ptp_list, plc_job, calib, tool_cycle_run, drill_run, plc_reset).

- Nguoi van hanh go dung `yes` (chu thuong, bo khoang trang hai dau). Thay cho 'XAC NHAN' cu (2026-12-24).
- Moi duong --real LUON hoi, ke ca khi khong co --confirm-home. --confirm-home chi quyet dinh co gui CONFIRM (xac nhan goc)
  hay khong; khong co thi PLC phai SAN SANG (D325 = 3) tu truoc.
- GUI (gui/proc_console.py) nhan dien PROMPT_TAG o cuoi dong chua xuong dong de mo cong xac nhan; GUI la noi duy nhat
  duoc tu tra loi (khi tat xem truoc va nguoi van hanh da xac nhan lan dau trong phien).
"""
WORD = 'yes'
PROMPT_TAG = 'Go yes de tiep tuc:'


def prompt(text):
    """Chuoi cau hoi day du (noi dung + PROMPT_TAG)."""
    return text.rstrip() + ' ' + PROMPT_TAG + ' '


def is_yes(answer):
    return answer is not None and answer.strip() == WORD


def ask_yes(text, _input=None):
    """In cau hoi, doc 1 dong. -> True chi khi go dung 'yes'. Het stdin (GUI dong) -> False."""
    try:
        return is_yes((_input or input)(prompt(text)))
    except EOFError:
        return False


HELD_TAG = 'MUI DANG GAN:'


def held_line(slot):
    """Dong cuoi cua script chay THAT: mui dang gan tren spindle (0 = trong, 1..4 = G1..G4). GUI chi tin dong nay (khong suy tu
    ma thoat); khong co dong nay sau khi da yes -> GUI coi la CHUA RO va khoa chay THAT toi khi nguoi van hanh chon lai."""
    return f'{HELD_TAG} ' + (f'G{int(slot)}' if slot else 'TRONG')


def parse_held(ln):
    """-> 0..4 hoac None neu dong khong phai held_line."""
    s = ln.strip()
    if not s.startswith(HELD_TAG):
        return None
    v = s[len(HELD_TAG):].strip()
    if v == 'TRONG':
        return 0
    return int(v[1]) if len(v) == 2 and v[0] == 'G' and v[1] in '1234' else None


def is_prompt(buf):
    """Dong chua xuong dong (stdout tien trinh con) co phai cau hoi xac nhan khong."""
    return buf.rstrip().endswith(PROMPT_TAG.rstrip())
