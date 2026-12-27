"""Talk to the STM32 (or the firmware simulator) and run trajectories on it.

    link = ArmLink.serial("/dev/ttyACM0")        # real board, needs pyserial
    link = ArmLink.simulator("../build/cell_sim")  # no hardware
    link.clear_fault(); link.home(); link.enable()
    link.run(trajectory)
"""

from __future__ import annotations

import subprocess
import time

from . import protocol as p
from .trajectory import Trajectory

POINT_CAPACITY = 256  # must match kPointCapacity in the firmware


class LinkError(RuntimeError):
    pass


class ArmLink:
    def __init__(self, write, read, close=None, timeout: float = 1.0):
        self._write = write  # write(bytes)
        self._read = read  # read() -> bytes available now (may be empty)
        self._close = close
        self._parser = p.Parser()
        self._seq = 0
        self.timeout = timeout
        self.status: p.Status | None = None
        self._acks: list = []

    # ---- ways to connect -------------------------------------------------
    @classmethod
    def serial(cls, port: str, baud: int = 921600):
        import serial  # pyserial

        s = serial.Serial(port, baud, timeout=0)
        return cls(s.write, lambda: s.read(4096), s.close)

    @classmethod
    def simulator(cls, path: str, *args: str):
        """Start the firmware simulator and talk to it over its stdin/stdout.

        Runs the cell controller, eight FOC joint drives and the motor models.
        """
        import os

        proc = subprocess.Popen([path, *args], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        os.set_blocking(proc.stdout.fileno(), False)

        def read():
            try:
                return proc.stdout.read(65536) or b""
            except BlockingIOError:
                return b""

        def write(data):
            proc.stdin.write(data)
            proc.stdin.flush()

        def close():
            proc.stdin.close()
            proc.wait(timeout=2)

        return cls(write, read, close)

    def close(self):
        if self._close:
            self._close()

    # ---- low level -------------------------------------------------------
    def _send(self, msg_type: int, payload: bytes = b""):
        self._seq = (self._seq + 1) & 0xFF
        self._write(p.encode(msg_type, payload, self._seq))

    def poll(self):
        """Read what has arrived; keeps self.status up to date."""
        data = self._read()
        if not data:
            time.sleep(0.0005)
            return
        for msg_type, _seq, payload in self._parser.feed(data):
            if msg_type == p.Msg.STATUS:
                self.status = p.Status.from_payload(payload)
            elif msg_type == p.Msg.ACK:
                self._acks.append((payload[0], p.Result(payload[1])))

    def _command(self, msg_type: int, payload: bytes = b"") -> p.Result:
        self._acks.clear()
        self._send(msg_type, payload)
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            self.poll()
            for t, result in self._acks:
                if t == msg_type:
                    return result
        raise LinkError(f"no reply to {p.Msg(msg_type).name}")

    def _check(self, msg_type, payload=b""):
        result = self._command(msg_type, payload)
        if result != p.Result.OK:
            raise LinkError(f"{p.Msg(msg_type).name} refused: {result.name}")

    def wait_for(self, condition, timeout: float = 5.0, what: str = "condition"):
        deadline = time.monotonic() + timeout
        last_ping = 0.0
        while time.monotonic() < deadline:
            self.poll()
            if self.status and condition(self.status):
                return self.status
            if time.monotonic() - last_ping > 0.1:
                self._send(p.Msg.PING)  # keeps the firmware's host watchdog happy
                last_ping = time.monotonic()
        raise LinkError(f"timed out waiting for {what}; last status {self.status}")

    # ---- commands --------------------------------------------------------
    def ping(self):
        self._check(p.Msg.PING)

    def clear_fault(self):
        self._check(p.Msg.CLEAR_FAULT)

    def home(self, mask: int = 0xFF):
        # The drives are configured at power-up; homing needs that finished.
        self.wait_for(lambda s: s.state != p.State.BOOT, what="drive start-up")
        self._check(p.Msg.HOME, bytes([mask]))
        self.wait_for(lambda s: s.homed_mask & mask == mask, what="homing")

    def enable(self):
        self._check(p.Msg.ENABLE)
        self.wait_for(lambda s: s.state == p.State.READY, what="drives enabled")

    def disable(self):
        self._check(p.Msg.DISABLE)

    def stop(self):
        self._check(p.Msg.STOP)

    def gripper(self, close: bool):
        self._check(p.Msg.GRIPPER, bytes([1 if close else 0]))

    def run(self, traj: Trajectory, on_status=None):
        """Stream a trajectory, keeping the firmware's buffer topped up.

        Gripper events wait for the arm to reach the event's point first.
        """
        events = sorted(traj.events)
        stops = [i for i, _ in events] + [len(traj.q) - 1]
        start = 1  # point 0 is where the arm already is
        for stop_index, event in zip(stops, [e for _, e in events] + [None]):
            i = start
            while i <= stop_index:
                self.poll()
                s = self.status
                if s is None:
                    continue
                if s.faults:
                    raise LinkError(f"arm fault: {s.faults!r}")
                room = s.buffer_free - 8  # leave some slack for frames in flight
                if room <= 0:
                    continue
                n = min(room, p.MAX_POINTS_PER_FRAME, stop_index + 1 - i)
                result = self._command(p.Msg.POINTS, p.points_payload(traj.q[i : i + n]))
                if result == p.Result.BUFFER_FULL:
                    continue
                if result != p.Result.OK:
                    raise LinkError(f"points refused: {result.name}")
                # Count the points as used until the next status says otherwise
                self.status.buffer_free -= n
                i += n
                if on_status:
                    on_status(self.status)
            start = stop_index + 1
            # wait until every point sent so far has been played
            self.wait_for(
                lambda s: s.buffer_free == POINT_CAPACITY and s.state == p.State.READY,
                timeout=10 + traj.duration,
                what="move to finish",
            )
            if event is not None:
                self.gripper(event == "close")
