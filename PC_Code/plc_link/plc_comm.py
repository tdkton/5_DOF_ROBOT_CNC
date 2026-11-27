"""
Python <-> Mitsubishi Q UDEH CPU communication (MC protocol, 3E frame, binary).

Device map (from PLC_Device_Map.md):
    PLC -> PC (continuously updated)
        D200 : Current Position   (32-bit, D200-D201)
        D202 : Current Velocity   (32-bit, D202-D203)
    PC -> PLC
        D100 : Command Position   (32-bit, D100-D101)
        D102 : Command Velocity   (32-bit, D102-D103)
    Bits PC -> PLC
        M20  : Move Absolute
        M23  : Reset Error

Install:  python -m pip install pymcprotocol
"""

import struct
import time

import pymcprotocol

# ---------------------------------------------------------------- config ----
PLC_IP = "192.168.250.52"
PLC_PORT = 5010          # decimal port Python connects to (see note in README/chat)

# Data type of the 32-bit values in the PLC:
#   "dint" -> signed 32-bit integer (DMOV / D-instructions)
#   "real" -> 32-bit float          (EMOV / E-instructions)
VALUE_TYPE = "dint"

PULSE_TIME = 0.1         # seconds a command bit stays ON before being reset

# Device addresses
D_CUR_POS = "D200"       # D200..D203 read in one request
D_CMD_POS = "D100"       # D100..D103 written in one request
M_MOVE_ABS = "M20"
M_RESET_ERR = "M23"


# --------------------------------------------------------------- helpers ----
def _words_to_value(lo, hi):
    """Two 16-bit words (low word first) -> Python int/float."""
    raw = struct.pack("<HH", lo & 0xFFFF, hi & 0xFFFF)
    return struct.unpack("<f" if VALUE_TYPE == "real" else "<i", raw)[0]


def _value_to_words(value):
    """Python int/float -> two signed 16-bit words (low word first)."""
    if VALUE_TYPE == "real":
        raw = struct.pack("<f", float(value))
    else:
        raw = struct.pack("<i", int(value))
    return list(struct.unpack("<hh", raw))


# ------------------------------------------------------------------- PLC ----
class QPlc:
    def __init__(self, ip=PLC_IP, port=PLC_PORT):
        self.ip = ip
        self.port = port
        self.plc = pymcprotocol.Type3E(plctype="Q")
        self.plc.setaccessopt(commtype="binary")

    def connect(self):
        self.plc.connect(self.ip, self.port)
        print(f"Connected to PLC {self.ip}:{self.port}")

    def close(self):
        self.plc.close()
        print("Disconnected")

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *exc):
        self.close()

    # ---- PLC -> PC ----
    def read_status(self):
        """Return (current_position, current_velocity) from D200 / D202."""
        w = self.plc.batchread_wordunits(headdevice=D_CUR_POS, readsize=4)
        return _words_to_value(w[0], w[1]), _words_to_value(w[2], w[3])

    # ---- PC -> PLC ----
    def write_command(self, position, velocity):
        """Write Command Position (D100) and Command Velocity (D102)."""
        words = _value_to_words(position) + _value_to_words(velocity)
        self.plc.batchwrite_wordunits(headdevice=D_CMD_POS, values=words)

    def _pulse(self, device):
        self.plc.batchwrite_bitunits(headdevice=device, values=[1])
        time.sleep(PULSE_TIME)
        self.plc.batchwrite_bitunits(headdevice=device, values=[0])

    def move_absolute(self, position=None, velocity=None):
        """Optionally write new command values, then pulse M20."""
        if position is not None and velocity is not None:
            self.write_command(position, velocity)
        self._pulse(M_MOVE_ABS)

    def reset_error(self):
        """Pulse M23."""
        self._pulse(M_RESET_ERR)


# ------------------------------------------------------------------ demo ----
if __name__ == "__main__":
    with QPlc() as plc:
        plc.reset_error()

        # Send one absolute move
        plc.move_absolute(position=10000, velocity=2000)

        # Monitor position/velocity for 5 s
        t_end = time.time() + 5
        while time.time() < t_end:
            pos, vel = plc.read_status()
            print(f"Pos: {pos:>12}   Vel: {vel:>10}")
            time.sleep(0.05)
