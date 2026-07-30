"""Frame sources for the thermal viewer.

Three of them, all pushing decoded records onto the same queue so the GUI does
not care where frames come from:

* :class:`SerialSource`    — a real board on a COM port
* :class:`SimulatedSource` — a synthetic moving hot blob, no hardware needed
* :class:`ReplaySource`    — a raw byte dump captured with ``--record-raw``

The simulator and the replay source both build real protocol bytes and push them
through the real :class:`~mlx_protocol.FrameParser`, so exercising the GUI without
a board still exercises the parser.

Every source runs one thread that owns its transport, and hands records over a
bounded queue with drop-oldest semantics: if the GUI falls behind, we want the
newest thermal frame, never a growing backlog of stale ones.
"""

from __future__ import annotations

import math
import queue
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

import mlx_protocol as proto

SIMULATOR_LABEL = "— Simulator —"


@dataclass
class PortChoice:
    """One entry in the port dropdown."""

    device: str
    label: str

    def __str__(self) -> str:
        return self.label


def list_ports() -> list[PortChoice]:
    """Enumerate serial ports, most-likely-board first, with the simulator last."""
    choices: list[PortChoice] = []

    try:
        from serial.tools import list_ports as _lp
    except ImportError:
        return [PortChoice(SIMULATOR_LABEL, SIMULATOR_LABEL)]

    for port in sorted(_lp.comports(), key=lambda p: p.device):
        bits = [port.device]
        if port.description and port.description != "n/a":
            bits.append(port.description)
        if port.vid is not None and port.pid is not None:
            bits.append(f"{port.vid:04X}:{port.pid:04X}")
        choices.append(PortChoice(port.device, "  —  ".join(bits)))

    # RP2040 CDC is 2E8A:000A; float those to the top so the usual case is default
    choices.sort(key=lambda c: (0 if "2E8A" in c.label.upper() else 1, c.device))
    choices.append(PortChoice(SIMULATOR_LABEL, SIMULATOR_LABEL))
    return choices


def put_drop_oldest(q: queue.Queue, item: object) -> None:
    """Enqueue, discarding the oldest item if the queue is full."""
    while True:
        try:
            q.put_nowait(item)
            return
        except queue.Full:
            try:
                q.get_nowait()
            except queue.Empty:
                return


# --------------------------------------------------------------------------
class BaseSource(threading.Thread):
    """Common plumbing: a stop event, an output queue, parser counters."""

    def __init__(self, out_queue: queue.Queue, name: str) -> None:
        super().__init__(name=f"mlx-{name}", daemon=True)
        self._q = out_queue
        self._stop_evt = threading.Event()
        self.parser = proto.FrameParser()
        self.display_name = name
        self.bytes_read = 0

    def stop(self, timeout: float = 2.0) -> None:
        self._stop_evt.set()
        if self.is_alive():
            self.join(timeout=timeout)

    @property
    def stopping(self) -> bool:
        return self._stop_evt.is_set()

    def send_command(self, text: str) -> bool:
        """Send an ASCII command line to the device. False if unsupported."""
        return False

    # helpers for subclasses -------------------------------------------------
    def _emit(self, record: object) -> None:
        put_drop_oldest(self._q, record)

    def _emit_bytes(self, data: bytes) -> None:
        self.bytes_read += len(data)
        for record in self.parser.feed(data):
            self._emit(record)

    def _notify(self, text: str, is_error: bool = False) -> None:
        self._emit(proto.SourceEvent(text=text, is_error=is_error))


# --------------------------------------------------------------------------
class SerialSource(BaseSource):
    """Read a real board off a serial port."""

    def __init__(
        self,
        out_queue: queue.Queue,
        port: str,
        baudrate: int = 115200,
        raw_tee: Path | None = None,
    ) -> None:
        super().__init__(out_queue, name=port)
        self.port = port
        self.baudrate = baudrate
        self.raw_tee = raw_tee
        self._serial = None
        self._write_lock = threading.Lock()

    def send_command(self, text: str) -> bool:
        ser = self._serial
        if ser is None:
            return False
        payload = (text.strip() + "\n").encode("ascii", errors="ignore")
        try:
            # pyserial does not promise thread safety across concurrent access,
            # and the reader thread is in read() while we do this — the lock keeps
            # two GUI-driven writes from interleaving, which is the part we own
            with self._write_lock:
                ser.write(payload)
                ser.flush()
            return True
        except Exception as exc:  # noqa: BLE001 - surfaced to the user, not swallowed
            self._notify(f"command write failed: {exc}", is_error=True)
            return False

    def run(self) -> None:
        try:
            import serial as pyserial
        except ImportError:
            self._notify("pyserial is not installed - pip install -r requirements.txt", True)
            return

        tee = None
        try:
            # baudrate is meaningless on a native USB CDC port but pyserial wants one
            self._serial = pyserial.Serial(self.port, self.baudrate, timeout=0.05)
        except Exception as exc:  # noqa: BLE001
            self._notify(f"could not open {self.port}: {exc}", is_error=True)
            return

        try:
            if self.raw_tee is not None:
                tee = open(self.raw_tee, "wb")
                self._notify(f"teeing raw bytes to {self.raw_tee}")

            self._notify(f"connected to {self.port}")
            # the board only sends INFO at boot, and we probably missed it, so ask
            self.send_command("i")

            while not self.stopping:
                try:
                    waiting = self._serial.in_waiting
                    data = self._serial.read(waiting if waiting else 1)
                except Exception as exc:  # noqa: BLE001
                    self._notify(f"read failed on {self.port}: {exc}", is_error=True)
                    break

                if not data:
                    continue

                if tee is not None:
                    tee.write(data)

                self._emit_bytes(data)

        finally:
            if tee is not None:
                tee.close()
            try:
                self._serial.close()
            except Exception:  # noqa: BLE001
                pass
            self._serial = None
            self._notify(f"disconnected from {self.port}")


# --------------------------------------------------------------------------
class SimulatedSource(BaseSource):
    """Synthetic scene so the whole GUI can be driven with no hardware attached.

    The scene is a room-temperature background with a vertical gradient, a static
    warm patch (think a radiator in frame), a hot blob orbiting the centre, and
    per-pixel noise. Two pixels are permanently dead so the masking path gets
    exercised too.
    """

    DEAD_PIXELS = ((5, 9), (18, 27))  # (row, col)

    def __init__(self, out_queue: queue.Queue, glitch: bool = False) -> None:
        super().__init__(out_queue, name=SIMULATOR_LABEL)
        self.glitch = glitch
        self._refresh_code = 4
        self._resolution_code = 2
        self._mode_code = 1
        self._streaming = True
        self._force_frame = False
        self._cmd_lock = threading.Lock()
        self._rng = np.random.default_rng(20260729)

    @property
    def _fps(self) -> float:
        return max(0.25, proto.REFRESH_HZ[self._refresh_code] / 2.0)

    def send_command(self, text: str) -> bool:
        """Handle the same command set the firmware does, so the GUI controls work."""
        text = text.strip()
        if not text:
            return False

        cmd, _, arg = text[0], text[1:2], text[1:].strip()
        value = int(arg) if arg.lstrip("-").isdigit() else None

        with self._cmd_lock:
            if cmd == "i":
                pass
            elif cmd == "s":
                self._streaming = not self._streaming
                self._emit_bytes(proto.pack_log(f"streaming {'on' if self._streaming else 'off'}"))
            elif cmd == "f":
                self._force_frame = True
                return True
            elif cmd == "r" and value is not None and 0 <= value <= 7:
                self._refresh_code = value
                self._emit_bytes(proto.pack_log(f"page rate {proto.refresh_name(value)}"))
            elif cmd == "a" and value is not None and 0 <= value <= 3:
                self._resolution_code = value
                self._emit_bytes(proto.pack_log(f"ADC resolution {proto.resolution_name(value)}"))
            elif cmd == "m" and value is not None and 0 <= value <= 1:
                self._mode_code = value
                self._emit_bytes(proto.pack_log(f"read mode {proto.mode_name(value)}"))
            elif cmd == "?":
                self._emit_bytes(proto.pack_log("simulator: i s f r a m ?"))
                return True
            else:
                self._emit_bytes(proto.pack_log(f"unknown command '{cmd}'", proto.LOG_WARN))
                return True

            self._emit_info()
        return True

    def _emit_info(self) -> None:
        self._emit_bytes(
            proto.pack_info(
                fw_version="SIMU1.00",
                serial_number=(0xDEAD, 0xBEEF, 0x0001),
                refresh_code=self._refresh_code,
                resolution_code=self._resolution_code,
                mode_code=self._mode_code,
                streaming=self._streaming,
            )
        )

    def _scene(self, t: float) -> np.ndarray:
        rows, cols = proto.ROWS, proto.COLS
        yy, xx = np.mgrid[0:rows, 0:cols].astype(np.float64)

        # background: 21 degC, a couple of degrees warmer towards the top
        scene = 21.0 + (rows - 1 - yy) / (rows - 1) * 2.0

        # static warm patch, bottom left
        scene[16:22, 2:9] += 4.5

        # hot blob orbiting the centre
        cx = cols / 2.0 + math.cos(t * 0.7) * 9.0
        cy = rows / 2.0 + math.sin(t * 0.9) * 6.0
        sigma = 3.2
        scene += 15.0 * np.exp(-(((xx - cx) ** 2 + (yy - cy) ** 2) / (2 * sigma**2)))

        # a cool spot so auto-ranging has something to hold on to at the bottom
        scene -= 3.0 * np.exp(-(((xx - 4.0) ** 2 + (yy - 4.0) ** 2) / (2 * 2.0**2)))

        # sensor noise: the MLX90640 NETD is ~0.1 K, chess mode shows a faint
        # checkerboard when the two subpages disagree
        scene += self._rng.normal(0.0, 0.12, size=scene.shape)
        if self._mode_code == 1:
            checker = ((yy.astype(int) + xx.astype(int)) % 2) * 0.08
            scene += checker

        for row, col in self.DEAD_PIXELS:
            scene[row, col] = np.nan

        return scene

    def run(self) -> None:
        self._notify("simulator running - no hardware required")
        self._emit_bytes(proto.pack_log("ARETAS MLX90640 THERMAL STREAM SIMU1.00"))
        self._emit_info()

        t0 = time.monotonic()
        frame_no = 0
        next_due = t0

        while not self.stopping:
            now = time.monotonic()

            with self._cmd_lock:
                streaming = self._streaming
                forced = self._force_frame
                self._force_frame = False

            if not (streaming or forced) or now < next_due:
                time.sleep(0.01)
                if not streaming and not forced:
                    next_due = now  # don't build up a backlog while paused
                continue

            next_due = max(now, next_due) + 1.0 / self._fps
            frame_no += 1
            elapsed = now - t0

            scene = self._scene(elapsed)
            ambient = 22.5 + 0.4 * math.sin(elapsed / 30.0)

            payload = proto.pack_frame(
                scene,
                frame_no=frame_no,
                device_ms=int(elapsed * 1000),
                ambient_c=ambient,
                humidity_pct=41.0 + 2.0 * math.sin(elapsed / 45.0),
                mode_code=self._mode_code,
                refresh_code=self._refresh_code,
                resolution_code=self._resolution_code,
            )

            if self.glitch and frame_no % 25 == 0:
                # deliberate line noise, so the resync/CRC counters can be seen working
                payload = b"\x00\xff\xaa\x55garbage" + payload

            self._emit_bytes(payload)


# --------------------------------------------------------------------------
class ReplaySource(BaseSource):
    """Replay a raw byte dump captured with ``--record-raw``."""

    def __init__(self, out_queue: queue.Queue, path: Path, fps: float = 4.0, loop: bool = False) -> None:
        super().__init__(out_queue, name=path.name)
        self.path = path
        self.fps = max(0.1, fps)
        self.loop = loop

    def run(self) -> None:
        try:
            data = self.path.read_bytes()
        except OSError as exc:
            self._notify(f"could not read {self.path}: {exc}", is_error=True)
            return

        self._notify(f"replaying {len(data)} bytes from {self.path.name} at {self.fps:g} fps")

        # feed a frame's worth at a time so playback is paced rather than instant
        step = proto.HDR_BYTES + proto.FRAME_PAYLOAD_BYTES + proto.CRC_BYTES

        while True:
            for offset in range(0, len(data), step):
                if self.stopping:
                    return
                self._emit_bytes(data[offset : offset + step])
                time.sleep(1.0 / self.fps)

            if not self.loop:
                break

        self._notify("replay finished")
