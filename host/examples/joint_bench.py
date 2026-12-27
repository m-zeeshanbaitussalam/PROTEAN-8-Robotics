"""Talk to ONE joint drive board on the bench over a USB-CAN adapter.

Needs python-can (pip install python-can) and any adapter it supports, for
example a CANable / candleLight clone (gs_usb or slcan), sold locally as
"USB to CAN adapter". 1 Mbit/s, 120 ohm termination at both ends.

    python examples/joint_bench.py --node 2 status            # watch state, angle, current, faults
    python examples/joint_bench.py --node 2 get all           # print every parameter
    python examples/joint_bench.py --node 2 set r_phase 0.047 # write one parameter (RAM)
    python examples/joint_bench.py --node 2 calibrate         # ~13 s, arm supported, then prints the result
    python examples/joint_bench.py --node 2 save              # parameters to flash (bridge must be off)

Use --interface slcan --channel COM5 (Windows) or /dev/ttyACM0, or
--interface gs_usb --channel 0, or --interface socketcan --channel can0 (Linux).

This tool never enables the bridge: it sends SYNC frames but no CMD, so the
drive stays OFF. Enabling is the cell controller's job.
"""
import argparse
import re
import struct
import sys
import time
from pathlib import Path

SYNC, CMD, STATUS, TELEM, PARAM, PARAM_REPLY = 0x080, 0x100, 0x180, 0x200, 0x280, 0x300
STATES = ["BOOT", "OFF", "ENABLING", "RUNNING", "HOLDING", "FAULT", "CALIBRATING", "NO_CALIBRATION"]
FAULTS = ["overcurrent", "bus over", "bus under", "winding temp", "board temp", "motor encoder",
          "output encoder", "cmd timeout", "following", "gate driver", "calibration", "limit", "twist"]
OP_READ, OP_WRITE, OP_SAVE, OP_CAL = 0, 1, 2, 3


def param_names():
    """Field order of jd::Params, read from the firmware header so it never drifts."""
    hdr = Path(__file__).resolve().parents[2] / "joint-firmware" / "core" / "params.hpp"
    body = hdr.read_text().split("struct Params {", 1)[1].split("};", 1)[0]
    names = []
    for line in body.splitlines():
        m = re.match(r"\s*float\s+(.*);", line.split("//")[0])
        if m:
            names += [p.split("=")[0].strip() for p in m.group(1).split(",")]
    return names


class Joint:
    def __init__(self, bus, node):
        import can

        self.can, self.bus, self.node = can, bus, node

    def _send(self, arb, data):
        self.bus.send(self.can.Message(arbitration_id=arb, data=bytes(data), is_extended_id=False))

    def param(self, op, index=0, value=0.0, timeout=0.5):
        self._send(PARAM + self.node, struct.pack("<BBxxf", op, index, value))
        end = time.time() + timeout
        while time.time() < end:
            m = self.bus.recv(0.05)
            if m and m.arbitration_id == PARAM_REPLY + self.node and m.data[0] == op and m.data[1] == index:
                return m.data[2], struct.unpack("<f", bytes(m.data[4:8]))[0]
        raise TimeoutError(f"no PARAM reply from node {self.node}")

    def poll(self, seconds, every=0.004):
        """Send SYNC frames and yield (status, telem) as they come back."""
        st, te = None, None
        end, nxt = time.time() + seconds, 0.0
        while time.time() < end:
            if time.time() >= nxt:
                self._send(SYNC, b"")
                nxt = time.time() + every
            m = self.bus.recv(0.002)
            if not m:
                continue
            if m.arbitration_id == STATUS + self.node:
                a, iq, sf, _ = struct.unpack("<ihBB", bytes(m.data))
                st = {"angle_deg": a * 1e-6 * 57.29578, "iq": iq * 0.01, "state": STATES[sf & 0x0F],
                      "output_ok": bool(sf & 0x10), "motor_ok": bool(sf & 0x20)}
            elif m.arbitration_id == TELEM + self.node:
                f, v, tw, tb, twist = struct.unpack("<HHbbh", bytes(m.data))
                te = {"faults": [n for i, n in enumerate(FAULTS) if f >> i & 1], "bus_v": v * 0.01,
                      "winding_c": tw, "board_c": tb, "twist_deg": twist * 1e-5 * 57.29578}
            if st and te:
                yield st, te


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--node", type=int, required=True, help="1..8 = J1..J6, B, C")
    ap.add_argument("--interface", default="slcan")
    ap.add_argument("--channel", default="/dev/ttyACM0")
    ap.add_argument("cmd", choices=["status", "get", "set", "calibrate", "save"])
    ap.add_argument("args", nargs="*")
    a = ap.parse_args()
    import can

    names = param_names()
    with can.Bus(interface=a.interface, channel=a.channel, bitrate=1_000_000) as bus:
        j = Joint(bus, a.node)
        if a.cmd == "status":
            last = 0
            for st, te in j.poll(3600):
                if time.time() - last > 0.2:
                    last = time.time()
                    print(f"\r{st['state']:<15} out {st['angle_deg']:9.3f} deg  iq {st['iq']:6.2f} A  "
                          f"bus {te['bus_v']:5.1f} V  wind {te['winding_c']:3d} C  "
                          f"faults {','.join(te['faults']) or 'none'}      ", end="", flush=True)
        elif a.cmd == "get":
            want = names if not a.args or a.args[0] == "all" else a.args
            for n in want:
                r, v = j.param(OP_READ, names.index(n))
                print(f"{n:<18} {v:.6g}" if r == 0 else f"{n:<18} error {r}")
        elif a.cmd == "set":
            n, v = a.args[0], float(a.args[1])
            r, back = j.param(OP_WRITE, names.index(n), v)
            print(f"{n} = {back:.6g}" if r == 0 else f"refused ({'bad index' if r == 1 else 'bridge is on'})")
        elif a.cmd == "save":
            r, _ = j.param(OP_SAVE, timeout=2.0)
            print("saved" if r == 0 else "refused: switch the bridge off first (or flash write failed)")
        elif a.cmd == "calibrate":
            print("Arm supported? Motor free to turn slowly for about 13 s. Starting.")
            r, _ = j.param(OP_CAL)
            if r:
                sys.exit("refused: the drive must be OFF or NO_CALIBRATION")
            seen = False
            for st, te in j.poll(30):
                if st["state"] == "CALIBRATING":
                    seen = True
                elif seen:
                    break
            print("finished in state", st["state"], "faults:", ", ".join(te["faults"]) or "none")
            for n in ["calibrated", "hall_dir", "gear_sign", "elec_offset", "hall_off_cos", "hall_off_sin",
                      "hall_gain_cos", "hall_gain_sin"]:
                print(f"  {n:<14} {j.param(OP_READ, names.index(n))[1]:.6g}")
            print("If 'calibrated' is 1, run 'save'.")


if __name__ == "__main__":
    main()
