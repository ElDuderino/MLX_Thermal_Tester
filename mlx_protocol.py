"""Wire protocol for the A800067 MLX90640 thermal stream.

This module is the Python half of the contract documented in PROTOCOL.md. The
other half is the packing code in
``RP2040Firmware/A800067-MLX90640-Thermal-Test/A800067-MLX90640-Thermal-Test.ino``.
If you change one, change both, and re-run ``mlx_thermal_viewer.py --selftest``.

Nothing here touches serial ports or Tk — it is pure bytes in, records out, so
the parser can be exercised from the simulator, from a replay file, or from a
real board with identical code paths.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Any

import numpy as np

# --------------------------------------------------------------------------
# constants — must match the #defines in the .ino
# --------------------------------------------------------------------------
MAGIC = b"\xaa\x55"
PROTO_VERSION = 0x01

MSG_FRAME = 0x01
MSG_LOG = 0x02
MSG_INFO = 0x03

LOG_INFO = 0
LOG_WARN = 1
LOG_ERROR = 2
LOG_LEVEL_NAMES = {LOG_INFO: "INFO", LOG_WARN: "WARN", LOG_ERROR: "ERROR"}

COLS = 32
ROWS = 24
NPIX = COLS * ROWS

HDR_BYTES = 6
CRC_BYTES = 2

FRAME_DESC_BYTES = 24
FRAME_PAYLOAD_BYTES = FRAME_DESC_BYTES + NPIX * 2  # 1560
INFO_PAYLOAD_BYTES = 24
LOG_TEXT_MAX = 200
LOG_PAYLOAD_MIN = 1
LOG_PAYLOAD_MAX = 1 + LOG_TEXT_MAX

PIXEL_INVALID = -32768

# struct layouts, little endian, no padding
FRAME_DESC_FMT = "<IIBBhhHBBBBHH"
INFO_FMT = "<8sHHHBBBBBBHH"

assert struct.calcsize(FRAME_DESC_FMT) == FRAME_DESC_BYTES
assert struct.calcsize(INFO_FMT) == INFO_PAYLOAD_BYTES

# refreshCode is a PAGE rate; a frame is two pages, so fps is half of this
REFRESH_HZ = (0.5, 1.0, 2.0, 4.0, 8.0, 16.0, 32.0, 64.0)
RESOLUTION_BITS = (16, 17, 18, 19)
MODE_NAMES = ("interleaved", "chess")

FLAG_READ_ERROR = 0x01
FLAG_AMBIENT_STALE = 0x02

# a runaway length field can never ask for more than this
MAX_PAYLOAD = max(FRAME_PAYLOAD_BYTES, INFO_PAYLOAD_BYTES, LOG_PAYLOAD_MAX)
# if the buffer grows past this without yielding a record something is very
# wrong (wrong port, wrong firmware) — drop it rather than grow without bound
MAX_BUFFER = 1 << 18


def crc16_ccitt(data: bytes) -> int:
    """CRC16-CCITT, init 0xFFFF, poly 0x1021, MSB first.

    Same implementation as ``crc16_ccitt()`` in the .ino and in the USB audio
    tool at ``AretasMQTTTopicMonitors/usb-audio-inference-experiment``.
    """
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def refresh_name(code: int) -> str:
    return f"{REFRESH_HZ[code]:g} Hz" if 0 <= code < len(REFRESH_HZ) else f"code {code}"


def resolution_name(code: int) -> str:
    return f"{RESOLUTION_BITS[code]} bit" if 0 <= code < len(RESOLUTION_BITS) else f"code {code}"


def mode_name(code: int) -> str:
    return MODE_NAMES[code] if 0 <= code < len(MODE_NAMES) else f"code {code}"


# --------------------------------------------------------------------------
# decoded records
# --------------------------------------------------------------------------
@dataclass
class ThermalFrame:
    """One 32x24 thermal image plus everything the board knew when it took it."""

    frame_no: int
    device_ms: int
    cols: int
    rows: int
    ambient_c: float | None
    humidity_pct: float | None
    emissivity: float
    mode_code: int
    refresh_code: int
    resolution_code: int
    flags: int
    read_errors: int
    invalid_pixels: int
    # rows x cols masked float32 in degC; masked where the board sent the sentinel
    temps: np.ma.MaskedArray

    @property
    def ambient_stale(self) -> bool:
        return bool(self.flags & FLAG_AMBIENT_STALE)

    @property
    def had_read_errors(self) -> bool:
        return bool(self.flags & FLAG_READ_ERROR)


@dataclass
class DeviceInfo:
    fw_version: str
    serial_number: tuple[int, int, int]
    cols: int
    rows: int
    refresh_code: int
    resolution_code: int
    mode_code: int
    streaming: bool
    i2c_khz: int
    emissivity: float

    @property
    def serial_hex(self) -> str:
        return "".join(f"{w:04X}" for w in self.serial_number)


@dataclass
class DeviceLog:
    level: int
    text: str

    @property
    def level_name(self) -> str:
        return LOG_LEVEL_NAMES.get(self.level, f"LVL{self.level}")


@dataclass
class SourceEvent:
    """Locally generated notice (connect, disconnect, error) — never from the wire."""

    text: str
    is_error: bool = False


Record = ThermalFrame | DeviceInfo | DeviceLog | SourceEvent


# --------------------------------------------------------------------------
# encoding — used by the simulator and the selftest, and doubles as the
# executable description of the layout
# --------------------------------------------------------------------------
def _wrap(msg_type: int, payload: bytes) -> bytes:
    return (
        MAGIC
        + bytes((msg_type, PROTO_VERSION))
        + struct.pack("<H", len(payload))
        + payload
        + struct.pack("<H", crc16_ccitt(payload))
    )


def temps_to_centi(temps: np.ndarray) -> np.ndarray:
    """degC float grid -> int16 centi-degC with the firmware's clamp and sentinel."""
    arr = np.asarray(temps, dtype=np.float64)
    out = np.full(arr.shape, PIXEL_INVALID, dtype=np.int16)
    good = np.isfinite(arr)
    out[good] = np.clip(np.round(arr[good] * 100.0), -32767, 32767).astype(np.int16)
    return out


def pack_frame(
    temps: np.ndarray,
    frame_no: int = 1,
    device_ms: int = 0,
    ambient_c: float | None = None,
    humidity_pct: float | None = None,
    emissivity: float = 0.95,
    mode_code: int = 1,
    refresh_code: int = 4,
    resolution_code: int = 2,
    read_errors: int = 0,
    ambient_stale: bool | None = None,
) -> bytes:
    """Build a FRAME record exactly as the firmware would."""
    centi = temps_to_centi(np.asarray(temps).reshape(ROWS, COLS))
    invalid = int(np.count_nonzero(centi == PIXEL_INVALID))

    if ambient_stale is None:
        ambient_stale = ambient_c is None

    flags = 0
    if read_errors:
        flags |= FLAG_READ_ERROR
    if ambient_stale:
        flags |= FLAG_AMBIENT_STALE

    def centi_or_sentinel(value: float | None) -> int:
        if value is None or not np.isfinite(value):
            return PIXEL_INVALID
        return int(np.clip(round(value * 100.0), -32767, 32767))

    desc = struct.pack(
        FRAME_DESC_FMT,
        frame_no,
        device_ms,
        COLS,
        ROWS,
        PIXEL_INVALID if ambient_stale else centi_or_sentinel(ambient_c),
        PIXEL_INVALID if ambient_stale else centi_or_sentinel(humidity_pct),
        int(round(emissivity * 1000)),
        mode_code,
        refresh_code,
        resolution_code,
        flags,
        read_errors,
        invalid,
    )
    return _wrap(MSG_FRAME, desc + centi.astype("<i2").tobytes())


def pack_info(
    fw_version: str = "MLXT1.00",
    serial_number: tuple[int, int, int] = (0x1234, 0x5678, 0x9ABC),
    refresh_code: int = 4,
    resolution_code: int = 2,
    mode_code: int = 1,
    streaming: bool = True,
    i2c_khz: int = 400,
    emissivity: float = 0.95,
) -> bytes:
    payload = struct.pack(
        INFO_FMT,
        fw_version.encode("ascii")[:8].ljust(8, b" "),
        serial_number[0],
        serial_number[1],
        serial_number[2],
        COLS,
        ROWS,
        refresh_code,
        resolution_code,
        mode_code,
        1 if streaming else 0,
        i2c_khz,
        int(round(emissivity * 1000)),
    )
    return _wrap(MSG_INFO, payload)


def pack_log(text: str, level: int = LOG_INFO) -> bytes:
    body = text.encode("ascii", errors="replace")[:LOG_TEXT_MAX]
    return _wrap(MSG_LOG, bytes((level,)) + body)


# --------------------------------------------------------------------------
# decoding
# --------------------------------------------------------------------------
def _decode_frame(payload: bytes) -> ThermalFrame:
    (
        frame_no,
        device_ms,
        cols,
        rows,
        ta_centi,
        rh_centi,
        emis_x1000,
        mode_code,
        refresh_code,
        resolution_code,
        flags,
        read_errors,
        invalid_pixels,
    ) = struct.unpack_from(FRAME_DESC_FMT, payload, 0)

    # the length check in _payload_len_ok() already pins the payload at 32x24, so
    # a descriptor claiming anything else means the firmware and this file have
    # drifted apart — say so rather than reshape into nonsense
    if cols * rows != NPIX:
        raise ValueError(f"frame claims {cols}x{rows} but the payload holds {NPIX} pixels")

    raw = np.frombuffer(payload, dtype="<i2", count=NPIX, offset=FRAME_DESC_BYTES)
    grid = np.ma.masked_equal(raw.reshape(rows, cols), PIXEL_INVALID).astype(np.float32) / 100.0

    return ThermalFrame(
        frame_no=frame_no,
        device_ms=device_ms,
        cols=cols,
        rows=rows,
        ambient_c=None if ta_centi == PIXEL_INVALID else ta_centi / 100.0,
        humidity_pct=None if rh_centi == PIXEL_INVALID else rh_centi / 100.0,
        emissivity=emis_x1000 / 1000.0,
        mode_code=mode_code,
        refresh_code=refresh_code,
        resolution_code=resolution_code,
        flags=flags,
        read_errors=read_errors,
        invalid_pixels=invalid_pixels,
        temps=grid,
    )


def _decode_info(payload: bytes) -> DeviceInfo:
    (
        fw,
        sn0,
        sn1,
        sn2,
        cols,
        rows,
        refresh_code,
        resolution_code,
        mode_code,
        streaming,
        i2c_khz,
        emis_x1000,
    ) = struct.unpack(INFO_FMT, payload)

    return DeviceInfo(
        fw_version=fw.decode("ascii", errors="replace").strip(),
        serial_number=(sn0, sn1, sn2),
        cols=cols,
        rows=rows,
        refresh_code=refresh_code,
        resolution_code=resolution_code,
        mode_code=mode_code,
        streaming=bool(streaming),
        i2c_khz=i2c_khz,
        emissivity=emis_x1000 / 1000.0,
    )


def _decode_log(payload: bytes) -> DeviceLog:
    return DeviceLog(level=payload[0], text=payload[1:].decode("ascii", errors="replace"))


def _payload_len_ok(msg_type: int, length: int) -> bool:
    if msg_type == MSG_FRAME:
        return length == FRAME_PAYLOAD_BYTES
    if msg_type == MSG_INFO:
        return length == INFO_PAYLOAD_BYTES
    if msg_type == MSG_LOG:
        return LOG_PAYLOAD_MIN <= length <= LOG_PAYLOAD_MAX
    return False


class FrameParser:
    """Resynchronising byte-stream parser.

    Feed it whatever ``Serial.read()`` handed you — record boundaries do not have
    to line up with read boundaries. Same shape as the ``FrameParser`` in the USB
    audio experiment tool.

    A candidate found at the magic is rejected on a bad version, an unknown
    message type, a length that does not match the type, or a CRC mismatch. On
    rejection exactly one byte is dropped and the hunt resumes, so an ``AA 55``
    that happens to occur inside pixel data costs one scan and nothing else.
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0
        self.resyncs = 0
        self.bytes_discarded = 0

    @property
    def pending_bytes(self) -> int:
        return len(self._buf)

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, data: bytes) -> list[Record]:
        self._buf.extend(data)
        records: list[Record] = []

        while True:
            idx = self._buf.find(MAGIC)

            if idx < 0:
                # keep one trailing byte: it might be the first half of a magic
                keep = 1 if self._buf.endswith(MAGIC[:1]) else 0
                drop = len(self._buf) - keep
                if drop > 0:
                    self.bytes_discarded += drop
                    del self._buf[:drop]
                break

            if idx > 0:
                self.bytes_discarded += idx
                self.resyncs += 1
                del self._buf[:idx]

            if len(self._buf) < HDR_BYTES:
                break

            msg_type = self._buf[2]
            version = self._buf[3]
            payload_len = self._buf[4] | (self._buf[5] << 8)

            if version != PROTO_VERSION or not _payload_len_ok(msg_type, payload_len):
                self._drop_one()
                continue

            total = HDR_BYTES + payload_len + CRC_BYTES
            if len(self._buf) < total:
                break  # incomplete, wait for the next read

            payload = bytes(self._buf[HDR_BYTES : HDR_BYTES + payload_len])
            want = self._buf[HDR_BYTES + payload_len] | (self._buf[HDR_BYTES + payload_len + 1] << 8)

            if crc16_ccitt(payload) != want:
                self.crc_errors += 1
                self._drop_one()
                continue

            del self._buf[:total]

            if msg_type == MSG_FRAME:
                records.append(_decode_frame(payload))
            elif msg_type == MSG_INFO:
                records.append(_decode_info(payload))
            else:
                records.append(_decode_log(payload))

        if len(self._buf) > MAX_BUFFER:
            self.bytes_discarded += len(self._buf)
            self._buf.clear()

        return records

    def _drop_one(self) -> None:
        self.resyncs += 1
        self.bytes_discarded += 1
        del self._buf[:1]


# --------------------------------------------------------------------------
# stats
# --------------------------------------------------------------------------
@dataclass
class FrameStats:
    minimum: float
    maximum: float
    mean: float
    median: float
    std: float
    p2: float
    p98: float
    min_col: int
    min_row: int
    max_col: int
    max_row: int
    valid: int
    centre_box: float
    extras: dict[str, Any] = field(default_factory=dict)

    @property
    def span(self) -> float:
        return self.maximum - self.minimum


def frame_stats(temps: np.ma.MaskedArray, centre_box: int = 4) -> FrameStats | None:
    """Statistics over the valid pixels only. None if the whole frame is masked."""
    valid = int(temps.count())
    if valid == 0:
        return None

    flat = temps.compressed()
    lo_idx = int(np.ma.argmin(temps))
    hi_idx = int(np.ma.argmax(temps))
    rows, cols = temps.shape

    half = max(1, centre_box // 2)
    r0, r1 = rows // 2 - half, rows // 2 + half
    c0, c1 = cols // 2 - half, cols // 2 + half
    centre = temps[r0:r1, c0:c1]
    centre_mean = float(centre.mean()) if centre.count() else float("nan")

    return FrameStats(
        minimum=float(flat.min()),
        maximum=float(flat.max()),
        mean=float(flat.mean()),
        median=float(np.median(flat)),
        std=float(flat.std()),
        p2=float(np.percentile(flat, 2)),
        p98=float(np.percentile(flat, 98)),
        min_row=lo_idx // cols,
        min_col=lo_idx % cols,
        max_row=hi_idx // cols,
        max_col=hi_idx % cols,
        valid=valid,
        centre_box=centre_mean,
    )
