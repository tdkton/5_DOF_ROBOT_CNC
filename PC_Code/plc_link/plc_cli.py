"""
Interactive CLI: live monitor of D200/D202 + command input (Windows console).

Usage:
    python plc_cli.py [--ip 192.168.250.52] [--port 5010] [--period 0.1]

Commands (type while the monitor keeps updating, then press Enter):
    go_pos <pos> <vel>   write D100=pos, D102=vel, then pulse M20 (Move Absolute)
    reset                pulse M23 (Reset Error)
    help                 show commands
    quit | exit          leave
"""

import argparse
import msvcrt
import os
import sys
import time

import plc_comm
from plc_comm import QPlc

HELP = (
    "Commands:\n"
    "  go_pos <pos> <vel>   write D100/D102 and pulse M20 (Move Absolute)\n"
    "  reset                pulse M23 (Reset Error)\n"
    "  help                 show this help\n"
    "  quit | exit          leave"
)

RECONNECT_DELAY = 2.0


def parse_number(text):
    return float(text) if plc_comm.VALUE_TYPE == "real" else int(text)


class Cli:
    def __init__(self, ip, port, period):
        self.ip = ip
        self.port = port
        self.period = period
        self.plc = None
        self.status = "connecting..."
        self.buf = ""
        self.running = True

    # ---- screen ----
    def redraw(self):
        sys.stdout.write(f"\r\x1b[K{self.status} | > {self.buf}")
        sys.stdout.flush()

    def log(self, msg):
        """Print a message above the live status line."""
        sys.stdout.write(f"\r\x1b[K{msg}\n")
        self.redraw()

    # ---- PLC ----
    def connect(self):
        try:
            plc = QPlc(self.ip, self.port)
            plc.plc.connect(self.ip, self.port)
            self.plc = plc
            self.log(f"Connected to {self.ip}:{self.port}")
        except Exception as e:
            self.plc = None
            self.status = f"DISCONNECTED ({e})"

    def drop(self, err):
        self.log(f"Communication error: {err}")
        try:
            self.plc.close()
        except Exception:
            pass
        self.plc = None
        self.status = "DISCONNECTED - retrying..."

    def poll(self):
        try:
            pos, vel = self.plc.read_status()
            self.status = (f"{time.strftime('%H:%M:%S')}  "
                           f"D200 Pos: {pos:>12}   D202 Vel: {vel:>10}")
        except Exception as e:
            self.drop(e)

    # ---- commands ----
    def execute(self, line):
        parts = line.split()
        if not parts:
            return
        cmd, args = parts[0].lower(), parts[1:]

        if cmd in ("quit", "exit"):
            self.running = False
            return
        if cmd == "help":
            self.log(HELP)
            return
        if self.plc is None:
            self.log("Not connected - command ignored")
            return

        try:
            if cmd == "go_pos":
                if len(args) != 2:
                    self.log("Usage: go_pos <pos> <vel>")
                    return
                pos, vel = parse_number(args[0]), parse_number(args[1])
                self.plc.move_absolute(position=pos, velocity=vel)
                self.log(f"go_pos -> D100={pos}, D102={vel}, M20 pulsed")
            elif cmd == "reset":
                self.plc.reset_error()
                self.log("reset -> M23 pulsed")
            else:
                self.log(f"Unknown command '{cmd}'. Type 'help'.")
        except ValueError:
            self.log(f"Invalid number (VALUE_TYPE = {plc_comm.VALUE_TYPE})")
        except Exception as e:
            self.drop(e)

    def handle_key(self, ch):
        if ch in ("\r", "\n"):
            line, self.buf = self.buf.strip(), ""
            if line:
                self.log(f"> {line}")
                self.execute(line)
        elif ch == "\x08":                 # Backspace
            self.buf = self.buf[:-1]
        elif ch == "\x1b":                 # Esc clears the input
            self.buf = ""
        elif ch == "\x03":                 # Ctrl+C
            raise KeyboardInterrupt
        elif ch in ("\x00", "\xe0"):       # arrow/function keys: skip 2nd code
            msvcrt.getwch()
        elif ch.isprintable():
            self.buf += ch

    # ---- main loop ----
    def run(self):
        os.system("")                      # enable ANSI escapes in Windows console
        print(f"PLC monitor  {self.ip}:{self.port}  (VALUE_TYPE={plc_comm.VALUE_TYPE})")
        print(HELP)
        self.connect()

        next_poll = next_retry = 0.0
        try:
            while self.running:
                now = time.time()
                if self.plc is None:
                    if now >= next_retry:
                        self.connect()
                        next_retry = now + RECONNECT_DELAY
                elif now >= next_poll:
                    self.poll()
                    next_poll = now + self.period

                while msvcrt.kbhit():
                    self.handle_key(msvcrt.getwch())

                self.redraw()
                time.sleep(0.02)
        except KeyboardInterrupt:
            pass
        finally:
            sys.stdout.write("\n")
            if self.plc is not None:
                self.plc.close()


def main():
    ap = argparse.ArgumentParser(description="Q UDEH CPU runtime monitor / command CLI")
    ap.add_argument("--ip", default=plc_comm.PLC_IP)
    ap.add_argument("--port", type=int, default=plc_comm.PLC_PORT)
    ap.add_argument("--period", type=float, default=0.1,
                    help="monitor refresh period in seconds (default 0.1)")
    a = ap.parse_args()
    Cli(a.ip, a.port, a.period).run()


if __name__ == "__main__":
    main()
