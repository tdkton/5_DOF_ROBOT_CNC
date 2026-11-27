# PLC Monitor CLI Guide

> **Phạm vi:** công cụ gỡ lỗi **1 trục (Axis 1)** qua D100/D102/D200/D202 và M20/M23. Điều khiển 4 trục, quỹ đạo và giao thức an toàn dùng `plc_job.py` và PLC V2: [CAU_TRUC_CODE_PLC.md](../../Mitsubishi_Code/CAU_TRUC_CODE_PLC.md), [PLC_Device_Map.md](PLC_Device_Map.md).

`plc_cli.py` is an interactive command-line tool for the Mitsubishi **Q UDEH CPU**. It shows
the axis position and velocity live and lets you send move and reset commands while the
values keep updating.

Related files:
- [plc_cli.py](plc_cli.py): the CLI
- [plc_comm.py](plc_comm.py): the PLC communication layer (`QPlc` class) the CLI uses
- [PLC_Python_Communication_Guide.md](PLC_Python_Communication_Guide.md): PLC and network setup
- [PLC_Device_Map.md](PLC_Device_Map.md): device map

---

## 1. Requirements

| Item | Requirement |
|---|---|
| OS | **Windows** (uses `msvcrt` for keyboard input; does not work in WSL) |
| Python | 3.8 or newer |
| Package | `python -m pip install pymcprotocol` |
| Terminal | Windows Terminal, PowerShell, cmd, or the VS Code integrated terminal |
| Network | PC on `192.168.250.x / 255.255.255.0`, and `ping 192.168.250.52` succeeds |
| PLC | Built-in Ethernet set to MC Protocol, TCP, Binary, online change enabled (see the communication guide) |

> Run it in a real terminal. Some IDE "Run" output panes don't pass single key presses
> through, and the input won't work there.

---

## 2. Devices Used

| Device | Direction | Used by | Meaning |
|---|---|---|---|
| **D200** (D200–D201) | PLC → PC | live monitor | Current Position (32-bit) |
| **D202** (D202–D203) | PLC → PC | live monitor | Current Velocity (32-bit) |
| **D100** (D100–D101) | PC → PLC | `go_pos` | Command Position (32-bit) |
| **D102** (D102–D103) | PC → PLC | `go_pos` | Command Velocity (32-bit) |
| **M20** | PC → PLC | `go_pos` | Move Absolute (pulse) |
| **M23** | PC → PLC | `reset` | Reset Error (pulse) |

---

## 3. Starting the CLI

```powershell
cd D:\Desktop\ThuanMan_RobotCNC\PC_Code\plc_link
python plc_cli.py
```

### Command-line options

| Option | Default | Description |
|---|---|---|
| `--ip` | `192.168.250.52` | PLC IP address (default comes from `PLC_IP` in `plc_comm.py`) |
| `--port` | `5010` | MC protocol port, **decimal** (default comes from `PLC_PORT`) |
| `--period` | `0.1` | How often D200/D202 are read, in seconds |
| `-h`, `--help` | — | Show the option help |

Examples:

```powershell
python plc_cli.py --period 0.05                    # refresh every 50 ms
python plc_cli.py --ip 192.168.250.60 --port 5011  # different PLC / port
```

---

## 4. Screen Layout

```
PLC monitor  192.168.250.52:5010  (VALUE_TYPE=dint)
Commands:
  go_pos <pos> <vel>   write D100/D102 and pulse M20 (Move Absolute)
  reset                pulse M23 (Reset Error)
  help                 show this help
  quit | exit          leave
Connected to 192.168.250.52:5010
> go_pos 10000 2000
go_pos -> D100=10000, D102=2000, M20 pulsed
14:32:07  D200 Pos:         5321   D202 Vel:       2000 | > _
└─ time ─┘└────── live values (updated every --period) ──────┘   └ your input
```

- The **bottom line** is the live status line. It redraws continuously.
- Everything **above** it is a log: the commands you entered and their results.
- What you type appears after `| >` on the status line. It stays there while the values update.

---

## 5. Commands

Type a command and press **Enter**. Commands are not case-sensitive.

### `go_pos <pos> <vel>`

Sends an absolute move.

1. Writes `pos` → **D100** and `vel` → **D102** in one request (D100–D103).
2. Turns **M20** ON, waits `PULSE_TIME` (0.1 s), and turns it OFF.

```
> go_pos 10000 2000
go_pos -> D100=10000, D102=2000, M20 pulsed
```

Negative values work: `go_pos -5000 1500`.

### `reset`

Turns **M23** (Reset Error) ON for `PULSE_TIME`, then OFF.

```
> reset
reset -> M23 pulsed
```

### `help`

Prints the list of commands.

### `quit` / `exit`

Closes the PLC connection and exits. **Ctrl+C** does the same.

### Keyboard keys

| Key | Action |
|---|---|
| Enter | Run the typed command |
| Backspace | Delete the last character |
| Esc | Clear the whole input |
| Ctrl+C | Exit |
| Arrow / function keys | Ignored (there is no command history) |

---

## 6. Number Format (`VALUE_TYPE`)

The CLI follows `VALUE_TYPE` in [plc_comm.py](plc_comm.py). The current value is shown in the
startup header.

| `VALUE_TYPE` | Ladder uses | Accepted input | Example |
|---|---|---|---|
| `"dint"` (default) | `DMOV`, `D+` … (32-bit integer) | Whole numbers only | `go_pos 10000 2000` |
| `"real"` | `EMOV`, `E+` … (32-bit float) | Decimals allowed | `go_pos 12.5 3.0` |

If you enter a decimal in `dint` mode, the CLI shows:
```
Invalid number (VALUE_TYPE = dint)
```

To change the mode, edit `plc_comm.py`:
```python
VALUE_TYPE = "real"
```

---

## 7. Connection Handling

- At startup the CLI tries to connect. If that fails, the status line shows
  `DISCONNECTED (<reason>)`.
- If communication fails while running (cable unplugged, PLC reset, timeout):
  - The error is logged: `Communication error: ...`
  - The status changes to `DISCONNECTED - retrying...`
  - The CLI tries to reconnect every **2 seconds** (`RECONNECT_DELAY` in `plc_cli.py`).
- While disconnected, `go_pos` and `reset` are ignored with `Not connected - command ignored`.
  `help` and `quit` still work.
- When the link comes back, `Connected to ...` is logged and monitoring resumes.

---

## 8. Typical Session

```powershell
python plc_cli.py
```
```
> reset                       # clear any error first
reset -> M23 pulsed
> go_pos 10000 2000           # move to 10000 at speed 2000
go_pos -> D100=10000, D102=2000, M20 pulsed
                              # watch D200 count up to 10000
> go_pos 0 1000               # go back to 0 slower
go_pos -> D100=0, D102=1000, M20 pulsed
> quit
Disconnected
```

To check that the values really reach the PLC, keep the GX Works2 **Watch** window open with
D100, D102, D200, D202, M20 and M23 (Data Type: Double Word [Signed] or Float) while you use
the CLI. Both can be connected at the same time.

---

## 9. Settings Reference

| Setting | File | Default | Purpose |
|---|---|---|---|
| `PLC_IP` | `plc_comm.py` | `192.168.250.52` | Default IP |
| `PLC_PORT` | `plc_comm.py` | `5010` | Default port (decimal) |
| `VALUE_TYPE` | `plc_comm.py` | `"dint"` | 32-bit integer or float |
| `PULSE_TIME` | `plc_comm.py` | `0.1` s | How long M20/M23 stay ON |
| `D_CUR_POS`, `D_CMD_POS`, `M_MOVE_ABS`, `M_RESET_ERR` | `plc_comm.py` | D200, D100, M20, M23 | Device addresses |
| `RECONNECT_DELAY` | `plc_cli.py` | `2.0` s | Time between reconnect attempts |
| `--period` | command line | `0.1` s | Monitor refresh rate |

---

## 10. How It Works (internals)

The CLI uses a single thread and a non-blocking loop, so PLC access is never concurrent
(the `pymcprotocol` socket is not thread-safe):

```
loop every 20 ms:
    if disconnected and retry time reached  -> try connect
    elif poll time reached                  -> read D200..D203, update status line
    while a key is waiting (msvcrt.kbhit)   -> add it to the input buffer / run command on Enter
    redraw the status line
```

- Each monitor cycle uses **one** batch read (D200–D203).
- `go_pos` uses **one** batch write (D100–D103) plus two bit writes (M20 ON/OFF).
- During the 0.1 s M20/M23 pulse, the monitor pauses briefly. This is expected.
- The status line uses the ANSI escape `\x1b[K` (clear to end of line), which is enabled
  with `os.system("")` at startup.

### Adding a new command

Add a branch in `Cli.execute()` in [plc_cli.py](plc_cli.py), for example a jog bit:

```python
elif cmd == "stop":
    self.plc.plc.batchwrite_bitunits(headdevice="M21", values=[1])
    self.log("stop -> M21 ON")
```

Then add a line for it to the `HELP` text.

---

## 11. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `ModuleNotFoundError: msvcrt` | Running on Linux/WSL. Use Windows Python. |
| `ModuleNotFoundError: pymcprotocol` | Run `python -m pip install pymcprotocol`. |
| Typing does nothing | Running inside an IDE output pane. Use a real terminal. |
| Strange characters like `←[K` | Old console without ANSI support. Use Windows Terminal or the VS Code terminal. |
| `DISCONNECTED (timed out)` | Wrong IP/port, PC not on the subnet, firewall, or PLC parameters not applied (CPU not reset). |
| Port confusion | GX Works2 shows the port in **hex**: `1392` = 5010 decimal. If it shows `5010`, use `--port 20496`. |
| Connects, but values are huge or wrong | `VALUE_TYPE` doesn't match the ladder (DINT vs REAL). |
| `go_pos` logs OK, but the axis doesn't move | The ladder doesn't detect the M20 pulse, or the axis is in error. Run `reset` first, check the M20 edge logic, or increase `PULSE_TIME`. |
| Monitor works, but `go_pos` / `reset` give a communication error | "Enable online change (FTP, MC Protocol)" is unchecked in GX Works2. |
| Cannot reconnect after a crash | The old TCP session is still open on the PLC (one client per Open Setting row). Wait a moment, or add another MC Protocol port. |
