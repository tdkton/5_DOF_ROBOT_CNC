# Python ↔ Mitsubishi Q UDEH CPU Communication Guide

> **Phạm vi:** công cụ gỡ lỗi **1 trục (Axis 1)** qua D100/D102/D200/D202 và M20/M23. Điều khiển 4 trục, quỹ đạo và giao thức an toàn dùng `plc_job.py` và PLC V2: [CAU_TRUC_CODE_PLC.md](../../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md), [PLC_Device_Map.md](PLC_Device_Map.md).

This guide explains how a Python program on a Windows PC reads and writes data on a
Mitsubishi **Q-series UDEH CPU** (Q03/04/06/10/13/20/26/50/100UDEHCPU). It uses the
CPU's built-in Ethernet port and the **MC protocol (3E frame, binary)**.

Implementation: [plc_comm.py](plc_comm.py)
Device map source: [PLC_Device_Map.md](PLC_Device_Map.md)

---

## 1. Overview

```
┌──────────────────────┐   Ethernet (TCP)    ┌──────────────────────┐
│  Windows PC          │  MC protocol 3E     │  Q UDEH CPU          │
│  Python + pymcprotocol│ ◄────────────────► │  Built-in Ethernet   │
│  e.g. 192.168.250.10 │    port 5010        │  192.168.250.52      │
└──────────────────────┘                     └──────────────────────┘
```

- **No WSL is needed.** `pymcprotocol` is pure Python and runs on normal Windows Python.
  WSL2 would make things harder because its NAT network often cannot reach the PLC directly.
- **No Mitsubishi runtime software is needed.** MX Component is optional (see section 8).

---

## 2. Device Map

| Direction | Device | Meaning | Size |
|---|---|---|---|
| PLC → PC | **D200** | Current Position | 32-bit (D200–D201) |
| PLC → PC | **D202** | Current Velocity | 32-bit (D202–D203) |
| PC → PLC | **D100** | Command Position | 32-bit (D100–D101) |
| PC → PLC | **D102** | Command Velocity | 32-bit (D102–D103) |
| PC → PLC | **M20** | Move Absolute (pulse) | bit |
| PC → PLC | **M23** | Reset Error (pulse) | bit |

| Connection | Value |
|---|---|
| CPU IP address | `192.168.250.52` |
| Port (decimal, as used by Python) | `5010` |

> The registers are spaced 2 apart, so each value is treated as **32 bits**, with the low word
> in the lower address. Whether that is a signed integer (DINT) or a float (REAL) depends on the
> ladder program (see section 5).

---

## 3. GX Works2 Configuration

### 3.1 Built-in Ethernet port

**Navigation → Parameter → PLC Parameter → Built-in Ethernet Port Setting**

| Setting | Value |
|---|---|
| IP Address Input Format | DEC |
| IP Address | `192.168.250.52` |
| Subnet Mask | `255.255.255.0` |
| Communication Data Code | **Binary Code** |
| ☑ Enable online change (FTP, MC Protocol) | **Checked**. Without it, Python can read but not write. |

### 3.2 Open Setting

Click **Open Setting...** and set one free row:

| Protocol | Open System | Host Station Port No. |
|---|---|---|
| **TCP** | **MC Protocol** | **`1392`** (hex) |

> ⚠️ **Port number is entered in HEX in GX Works2.**
> `5010` decimal = `0x1392`, so the field should show `1392`.
> If the field shows `5010`, the real port is `0x5010` = **20496** decimal.
> In that case, set `PLC_PORT = 20496` in `plc_comm.py`.

Each Open Setting row accepts **only one TCP client at a time**. If several programs (or a
crashed script that didn't close) need to connect, add more MC Protocol rows with different ports.

### 3.3 Download and restart

1. **Online → Write to PLC** and include **Parameter**.
2. **Reset the CPU** (RESET switch) or power-cycle it. Ethernet parameter changes only take
   effect after a reset.

### 3.4 Ladder requirements

- **M20 / M23** should act on the **rising edge** (`PLS`, or a `-|↑|-` contact). Python turns the
  bit ON for `PULSE_TIME` (0.1 s) and then OFF.
- The ladder must copy the actual position and velocity into **D200 / D202** continuously
  (the V2 `P_IN` program does this).
- The ladder must use **D100 / D102** as the target position and velocity for the
  absolute move.

---

## 4. PC Setup (Windows)

### 4.1 Network adapter

Control Panel → Network Connections → Ethernet → IPv4 → *Use the following IP address*:

| Field | Value |
|---|---|
| IP address | `192.168.250.10` (any free address on `192.168.250.x`) |
| Subnet mask | `255.255.255.0` |
| Gateway | (leave empty) |

Test the link:

```powershell
ping 192.168.250.52
```

### 4.2 Python packages

```powershell
python -m pip install pymcprotocol
```

### 4.3 Firewall

If `ping` works but Python times out, allow Python through Windows Defender Firewall, or set
the Ethernet network profile to **Private**.

---

## 5. Configuration in `plc_comm.py`

```python
PLC_IP = "192.168.250.52"
PLC_PORT = 5010          # decimal

VALUE_TYPE = "dint"      # "dint" or "real"
PULSE_TIME = 0.1         # seconds a command bit stays ON

D_CUR_POS = "D200"       # D200..D203 read in one request
D_CMD_POS = "D100"       # D100..D103 written in one request
M_MOVE_ABS = "M20"
M_RESET_ERR = "M23"
```

| Ladder uses | Set `VALUE_TYPE` to |
|---|---|
| `DMOV`, `D+`, `D*` … (32-bit integer) | `"dint"` |
| `EMOV`, `E+`, `E*` … (32-bit float) | `"real"` |

---

## 6. API

The `QPlc` class in [plc_comm.py](plc_comm.py) wraps `pymcprotocol.Type3E(plctype="Q")`.

| Method | Devices | Description |
|---|---|---|
| `connect()` / `close()` | — | Open or close the TCP connection. Also usable as `with QPlc() as plc:` |
| `read_status()` | D200–D203 | Returns `(position, velocity)` from one batch read |
| `write_command(pos, vel)` | D100–D103 | Writes both values in one batch write |
| `move_absolute(pos=None, vel=None)` | D100–D103, M20 | Optionally writes new values, then pulses M20 |
| `reset_error()` | M23 | Pulses M23 |

### 6.1 Example

```python
import time
from plc_comm import QPlc

with QPlc() as plc:
    plc.reset_error()
    plc.move_absolute(position=10000, velocity=2000)

    for _ in range(100):
        pos, vel = plc.read_status()
        print(pos, vel)
        time.sleep(0.05)
```

Run the built-in demo:

```powershell
python plc_comm.py
```

### 6.2 How 32-bit values are packed

The MC protocol transfers 16-bit words. A 32-bit value is split into two words, low word first:

```python
import struct
# PLC -> Python
raw = struct.pack("<HH", lo & 0xFFFF, hi & 0xFFFF)
value = struct.unpack("<i", raw)[0]      # "<f" for REAL
# Python -> PLC
lo, hi = struct.unpack("<hh", struct.pack("<i", value))
```

### 6.3 Raw pymcprotocol calls (reference)

```python
import pymcprotocol
plc = pymcprotocol.Type3E(plctype="Q")
plc.setaccessopt(commtype="binary")
plc.connect("192.168.250.52", 5010)

plc.batchread_wordunits(headdevice="D200", readsize=4)
plc.batchwrite_wordunits(headdevice="D100", values=[lo1, hi1, lo2, hi2])
plc.batchread_bitunits(headdevice="M20", readsize=4)
plc.batchwrite_bitunits(headdevice="M20", values=[1])

plc.close()
```

---

## 7. Performance Notes

- One MC protocol request over TCP usually takes about **5–20 ms**, depending on the CPU scan
  and network.
- Group data into **contiguous blocks** (as `plc_comm.py` does with D100–D103 and D200–D203)
  so each cycle needs as few requests as possible.
- For a 6-DOF platform, place all 6 axis setpoints in one contiguous D block (e.g. D100–D111)
  and write them with a single `batchwrite_wordunits`.
- Keep one connection open for the whole session. Don't reconnect on every cycle.

---

## 8. Alternative: MX Component (optional)

If Mitsubishi **MX Component** is installed and a logical station is configured in its
*Communication Setup Utility*:

```python
import win32com.client          # python -m pip install pywin32
plc = win32com.client.Dispatch("ActUtlType.ActUtlType")
plc.ActLogicalStationNumber = 1
print(plc.Open())               # 0 = OK
ret, val = plc.GetDevice("D200", 0)
plc.SetDevice("D100", 123)
plc.Close()
```

- Runs on Windows only (never inside WSL), needs a license, and older versions need 32-bit Python.
- Also supports USB and other connection routes.
- `pymcprotocol` is recommended for this project.

---

## 9. Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| `ping` fails | PC is not on the `192.168.250.x` subnet, or there is a cable/adapter problem. |
| Connection refused / timeout | Parameters were not written, the CPU was not reset, the port is wrong (hex vs decimal), or the firewall is blocking it. |
| Connects, but every read fails | Data code mismatch. Use **Binary Code** in GX Works2 and `commtype="binary"` in Python. |
| Reads work, writes fail | **Enable online change (FTP, MC Protocol)** is unchecked. |
| Works once, then cannot reconnect | The previous connection is still open (one client per Open Setting row). Close the old script, wait, or add another port row. |
| Values look huge or wrong | Wrong `VALUE_TYPE` (DINT vs REAL), or the ladder stores 16-bit instead of 32-bit values. |
| Move doesn't start | The ladder doesn't detect the M20 pulse. Check edge logic, increase `PULSE_TIME`, or clear an existing error with `reset_error()` first. |

---

## 10. Checklist

- [ ] GX Works2: IP `192.168.250.52`, Binary Code, online change enabled
- [ ] Open Setting: TCP / MC Protocol / port `1392` hex (= 5010 decimal)
- [ ] Parameters written to the PLC and the CPU reset
- [ ] PC IP set to `192.168.250.x` / `255.255.255.0`
- [ ] `ping 192.168.250.52` succeeds
- [ ] `pip install pymcprotocol`
- [ ] `VALUE_TYPE` matches the ladder (DINT/REAL)
- [ ] `python plc_comm.py` prints position and velocity
