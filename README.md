# MLX_Thermal_Tester

Live thermal viewer for the MLX90640 (32×24) module on an Aretas Sentinel v06
A800067 board.

The board runs
[`RP2040Firmware/A800067-MLX90640-Thermal-Test`](../RP2040Firmware/A800067-MLX90640-Thermal-Test),
which streams every frame out the USB serial port as a framed binary record.
This app picks a COM port, decodes the stream, and gives you a false-colour
image, pixel statistics, probes, an ROI, and snapshot/record.

![thermal panel: ironbow colormap, min/max markers, three probes and an ROI](docs/thermal-panel.png)

*The thermal panel, captured from `--simulate`: ironbow ramp, ▼/▲ on the coldest
and hottest pixels, probes P1–P3, a dashed ROI, and the two small grey squares
that mark the simulator's dead pixels.*

## Setup

**Run this with the Windows interpreter.** WSL cannot see COM ports, so a Linux
venv will show an empty port list.

```powershell
cd MLX_Thermal_Tester
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

## Run

```powershell
.\.venv\Scripts\python.exe mlx_thermal_viewer.py              # pick a port in the GUI
.\.venv\Scripts\python.exe mlx_thermal_viewer.py --port COM7
.\.venv\Scripts\python.exe mlx_thermal_viewer.py --simulate    # no hardware needed
```

Useful flags:

| flag | what it does |
|---|---|
| `--simulate` | synthetic moving hot blob, so you can work on the GUI with no board |
| `--glitch` | with `--simulate`, injects line noise so you can watch the resync counters work |
| `--record-raw dump.bin` | tee every received byte to a file |
| `--replay dump.bin` | play a `--record-raw` file back through the viewer |
| `--cmap ironbow` | initial colormap |
| `--units F` | start in Fahrenheit |
| `--flip-x` / `--flip-y` | mirror the image to match how the module is mounted |
| `--size small\|medium\|large` | thermal panel size |
| `--list-ports` | print the serial ports and exit |
| `--selftest` | headless protocol checks, exits non-zero on failure |
| `--smoketest` | drives the real GUI against the simulator, exercising every control |

## Using it

**Connection bar** — pick a port and hit Connect. RP2040 CDC ports (`2E8A:…`) are
sorted to the top, and `— Simulator —` is always the last entry. The baud rate is
cosmetic: this is a native USB port, so the nominal rate is ignored. The status
line shows live fps, frame count, CRC errors and resyncs — on a healthy link the
last two stay at zero.

**Mouse on the image**

- click — drop a probe (up to 5, oldest is retired after that)
- drag — box an ROI, which reports its own min / mean / max
- hover — live cursor readout of the pixel under the pointer
- *Clear probes* also clears the ROI

**Reading the image**

- ▼ marks the coldest pixel, ▲ the hottest
- small grey squares mark invalid pixels. By default *Fill bad px* replaces them
  with the mean of their valid neighbours purely for display — without it a
  single dead pixel smears into a 4-pixel block, because matplotlib resamples the
  mask along with the data and the interpolation kernel spans four input pixels.
  Statistics always come from the unfilled data.
- **Auto range** with *Robust* on scales the colormap to the 2nd–98th percentile,
  so one hot pixel cannot flatten the whole scene. Turn *Robust* off for true
  min–max, or use *Grab current* to freeze the present range into the manual
  boxes when you want successive frames to be comparable.

**Board controls** send commands back down the port: page rate, ADC resolution,
chess vs interleaved, and stream pause. The dropdowns re-sync themselves from the
INFO record the board sends after every change, so they always show what the
board actually has, not what you asked for.

Note the rate is a **page** rate and a frame is two pages, so 8 Hz gives 4 fps.

**Capture** — *Snapshot* writes `captures/mlx_<timestamp>.png` (as rendered) plus
a `.csv` of the raw °C grid. *Record CSV* streams one row per frame
(`iso_time, frame_no, device_ms, ambient_c, humidity_pct`, then 768 pixel
columns), flushed as it goes so a crash still leaves usable data. Recording keeps
running while the view is frozen.

## Layout

| file | what's in it |
|---|---|
| `PROTOCOL.md` | the wire format, authoritative — the firmware must agree with it |
| `mlx_protocol.py` | framing, CRC, resyncing parser, encoders, frame statistics |
| `mlx_source.py` | port enumeration, serial reader thread, simulator, replay |
| `mlx_palette.py` | colormaps, including the custom `ironbow` ramp |
| `mlx_thermal_viewer.py` | the Tk window, plus `--selftest` and `--smoketest` |
| `tools/crosscheck_firmware.py` | compiles the firmware's own packing code and checks it against `mlx_protocol.py` |

The simulator and the replay source both emit real protocol bytes through the
real parser, so working without a board still exercises the decode path.

## Verification

Three levels, none of which need a board:

```powershell
.\.venv\Scripts\python.exe mlx_thermal_viewer.py --selftest    # protocol, 38 checks
.\.venv\Scripts\python.exe mlx_thermal_viewer.py --smoketest   # GUI, 42 controls
```

```bash
python3 tools/crosscheck_firmware.py                           # run from WSL/Linux
```

The cross-check is the interesting one: it lifts `crc16_ccitt`, `put_u16/u32/i16`,
`toCenti` and the whole frame-descriptor block **verbatim** out of the `.ino`,
compiles them with `gcc -Wall -Wextra -Werror`, runs them, and decodes the result
with `mlx_protocol.py`. Deliberate NaN, infinity and out-of-range pixels are
included, so the masking and clamping paths get checked too. If you edit either
side of the protocol, run this — it is what catches a C-versus-Python layout
disagreement without hardware. It needs `gcc`, so run it from WSL, not Windows.

After that, the only thing left to confirm on real hardware is the I2C bring-up
and the sensor itself.

## Troubleshooting

**No ports listed** — you are running the WSL/Linux interpreter, or the board is
not plugged in. Try `--list-ports`.

**Connected but no frames** — the board only sends INFO at boot, so check the
device log pane; the app asks for a fresh one on connect. `MLX90640 not found at
0x33` means the camera is not answering on the primary bus. A fast-blinking LED
on the board means the same thing. If the log is empty entirely, you are probably
on the wrong COM port.

**CRC errors climbing** — something else is writing to the port, or the firmware
and `mlx_protocol.py` have drifted apart. Run `--selftest`; it checks the Python
side against a golden record transcribed from the firmware's packing code.

**Ambient reads "unavailable"** — no SHT31 answered at 0x45 or 0x44, or its
reading is more than 10 s old. The thermal array is unaffected.
