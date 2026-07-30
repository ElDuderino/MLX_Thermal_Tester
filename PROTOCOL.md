# MLX90640 thermal stream protocol

The transport between the RP2040 board and this viewer is **binary only** — every
byte the board sends, including log text, is wrapped in a record. Nothing can
land between frames and desync the parser.

Producer: `RP2040Firmware/A800067-MLX90640-Thermal-Test/A800067-MLX90640-Thermal-Test.ino`
Consumer: `mlx_protocol.py`

The two must agree byte for byte. `mlx_thermal_viewer.py --selftest` asserts the
Python side against a hand-transcribed golden record.

All multi-byte integers are **little endian**. The board is little endian, so the
firmware packs with explicit byte writes rather than casting a struct.

## Record framing

```
offset  size  field
0       1     0xAA           magic 0
1       1     0x55           magic 1
2       1     msgType        0x01 FRAME, 0x02 LOG, 0x03 INFO
3       1     version        0x01
4       2     payloadLen     uint16 LE
6       N     payload        payloadLen bytes
6+N     2     crc            uint16 LE, CRC16-CCITT over the PAYLOAD ONLY
```

CRC16-CCITT: init `0xFFFF`, polynomial `0x1021`, MSB-first, no final xor.
`crc16_ccitt(b"123456789") == 0x29B1`. This is the same CRC and the same magic
used by the USB audio path in `Sentinel-v06-RP2040-A800067-USB-Audio`.

The parser resynchronises by hunting for `AA 55`, then rejecting the candidate on
any of: bad version, unknown msgType, a `payloadLen` that does not match the
msgType, or a CRC mismatch. A rejected candidate discards exactly one byte and
the hunt resumes, so a magic sequence occurring inside pixel data costs at most
one wasted scan.

## msgType 0x01 — FRAME

`payloadLen` is always **1560** (24 byte descriptor + 768 × int16).

```
offset  type    field             notes
 0      uint32  frameNo           1-based, monotonic since boot
 4      uint32  millis            board millis() at capture
 8      uint8   cols              32
 9      uint8   rows              24
10      int16   taCentiC          SHT31 ambient, degC x100, -32768 = unavailable
12      int16   rhCentiPct        SHT31 relative humidity, % x100, -32768 = unavailable
14      uint16  emissivityX1000   950; fixed inside Adafruit_MLX90640::getFrame()
16      uint8   modeCode          0 interleaved, 1 chess
17      uint8   refreshCode       0..7 -> 0.5 1 2 4 8 16 32 64 Hz (PAGE rate)
18      uint8   resolutionCode    0..3 -> 16 17 18 19 bit ADC
19      uint8   flags             bit0 a getFrame() has failed since boot
                                  bit1 ambient missing or stale (>10 s old)
20      uint16  readErrCount      failed getFrame() calls since boot
22      uint16  invalidPixels     sentinel pixels in this frame
24      int16   pixels[768]       degC x100, ROW MAJOR, -32768 = invalid
```

`refreshCode` is a **page** rate and `getFrame()` reads two pages per image, so
the frame rate on the wire is half the named rate: code 4 (8 Hz) gives 4 fps.

Pixel packing is `lroundf(t * 100)` clamped to ±32767. NaN and infinity become
`-32768`, which the viewer turns into a masked element so it neither renders nor
pollutes the statistics.

Row major means index `r * 32 + c`. Row 0 is the first row the driver writes;
whether that is the top of the scene depends on how the module is mounted, hence
the flip X / flip Y checkboxes in the viewer.

## msgType 0x02 — LOG

`payloadLen` is 1..201.

```
offset  type    field
0       uint8   level    0 info, 1 warn, 2 error
1       N-1     text     ASCII, not NUL terminated
```

## msgType 0x03 — INFO

`payloadLen` is always **24**. Sent at boot, after any config change, and on
demand via the `i` command.

```
offset  type      field
 0      char[8]   fwVersion         exactly 8 chars, no terminator
 8      uint16    serialNumber[0]
10      uint16    serialNumber[1]
12      uint16    serialNumber[2]
14      uint8     cols
15      uint8     rows
16      uint8     refreshCode
17      uint8     resolutionCode
18      uint8     modeCode
19      uint8     streaming         0 paused, 1 streaming
20      uint16    i2cClockKHz
22      uint16    emissivityX1000
```

## Commands (viewer -> board)

Plain ASCII, newline terminated. The board reads a line at a time, so a typo
costs one warning log rather than a desync.

```
i          re-send INFO
s          toggle streaming (pause / resume)
f          send a single frame while paused
r <0-7>    page rate code
a <0-3>    ADC resolution code
m <0|1>    0 interleaved, 1 chess
?          log the help text
```

Every command answers with a LOG record; `r`, `a`, `m` and `s` also answer with a
fresh INFO.

## Bandwidth

A FRAME is 1568 bytes on the wire. At the default 4 fps that is 6.3 KB/s, and at
the fastest useful setting (code 6, 32 Hz page rate, 16 fps) it is 25 KB/s.
Both are nothing for USB CDC, which ignores the nominal baud rate entirely.
