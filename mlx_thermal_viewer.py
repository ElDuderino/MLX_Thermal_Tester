"""Live viewer for the A800067 MLX90640 thermal stream.

Companion to ``RP2040Firmware/A800067-MLX90640-Thermal-Test``. Pick a COM port,
watch the 32x24 array in false colour, read out pixel statistics, drop probes,
box an ROI, and snapshot or record what you see.

    python mlx_thermal_viewer.py                 # pick a port in the GUI
    python mlx_thermal_viewer.py --port COM7
    python mlx_thermal_viewer.py --simulate      # no hardware needed
    python mlx_thermal_viewer.py --selftest      # headless protocol checks

Run it with the WINDOWS interpreter. WSL cannot see COM ports.
"""

from __future__ import annotations

import argparse
import csv
import queue
import sys
import time
import tkinter as tk
from collections import deque
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, scrolledtext, ttk

import matplotlib
import numpy as np

matplotlib.use("TkAgg")

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

import mlx_palette  # noqa: E402
import mlx_protocol as proto  # noqa: E402
import mlx_source as sources  # noqa: E402

APP_TITLE = "Aretas MLX90640 Thermal Viewer"
CAPTURE_DIR = Path(__file__).resolve().parent / "captures"

POLL_MS = 25            # how often the GUI drains the record queue
QUEUE_DEPTH = 8         # bounded, drop-oldest: latency beats completeness here
MAX_PROBES = 5
LOG_MAX_LINES = 500

BG = "#1e1e1e"
FG = "#e6e6e6"
ACCENT = "#4ec9b0"

INTERPOLATIONS = ("nearest", "bilinear", "bicubic", "lanczos", "gaussian")
FIGURE_SIZES = {"small": (5.0, 3.9), "medium": (6.6, 5.1), "large": (8.4, 6.5)}


# ==========================================================================
# recording
# ==========================================================================
class CsvRecorder:
    """One CSV row per frame, flushed as it goes so a crash still leaves data."""

    def __init__(self, path: Path, rows: int, cols: int) -> None:
        self.path = path
        self.rows = rows
        self.cols = cols
        self.frames = 0
        self._fh = open(path, "w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._fh)
        header = ["iso_time", "frame_no", "device_ms", "ambient_c", "humidity_pct"]
        header += [f"px_r{r}_c{c}" for r in range(rows) for c in range(cols)]
        self._writer.writerow(header)

    def write(self, frame: proto.ThermalFrame) -> None:
        flat = frame.temps.filled(np.nan).ravel()
        row = [
            datetime.now().isoformat(timespec="milliseconds"),
            frame.frame_no,
            frame.device_ms,
            "" if frame.ambient_c is None else f"{frame.ambient_c:.2f}",
            "" if frame.humidity_pct is None else f"{frame.humidity_pct:.2f}",
        ]
        row += ["" if not np.isfinite(v) else f"{v:.2f}" for v in flat]
        self._writer.writerow(row)
        self.frames += 1
        self._fh.flush()

    def close(self) -> None:
        self._fh.close()


# ==========================================================================
# viewer
# ==========================================================================
class ThermalViewer:
    def __init__(self, root: tk.Tk, args: argparse.Namespace) -> None:
        self.root = root
        self.args = args

        self.queue: queue.Queue = queue.Queue(maxsize=QUEUE_DEPTH)
        self.source: sources.BaseSource | None = None

        self.latest: proto.ThermalFrame | None = None
        self.info: proto.DeviceInfo | None = None

        self.frames_seen = 0
        self._frame_times: deque[float] = deque(maxlen=30)

        self.probes: list[tuple[int, int]] = []     # (row, col) in sensor space
        self.roi: tuple[int, int, int, int] | None = None   # r0, c0, r1, c1 inclusive
        self._drag_start: tuple[float, float] | None = None
        self.cursor_rc: tuple[int, int] | None = None

        self.recorder: CsvRecorder | None = None
        self.display_paused = False

        self._ports: list[sources.PortChoice] = []
        self._stat_vars: dict[str, tk.StringVar] = {}

        self._build_ui()
        self._poll_handle: str | None = self.root.after(POLL_MS, self._poll_queue)
        self._autostart()

    # ----------------------------------------------------------------- UI
    def _build_ui(self) -> None:
        self.root.title(APP_TITLE)
        self.root.configure(bg=BG)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.minsize(1120, 760)

        style = ttk.Style(self.root)
        # 'clam' is the only built-in theme that honours background colours on
        # every platform; without it the dark panels come out light grey on Windows
        with_clam = "clam" in style.theme_names()
        if with_clam:
            style.theme_use("clam")
        style.configure(".", background=BG, foreground=FG, fieldbackground="#2d2d2d")
        style.configure("TLabelframe", background=BG, foreground=ACCENT)
        style.configure("TLabelframe.Label", background=BG, foreground=ACCENT)
        style.configure("TFrame", background=BG)
        style.configure("TLabel", background=BG, foreground=FG)
        style.configure("TCheckbutton", background=BG, foreground=FG)
        style.configure("TRadiobutton", background=BG, foreground=FG)
        style.configure("TButton", background="#3c3c3c", foreground=FG)
        style.map("TButton", background=[("active", "#4a4a4a")])
        style.configure("Stat.TLabel", font=("Consolas", 9))
        style.configure("StatKey.TLabel", font=("Consolas", 9), foreground="#9a9a9a")

        self._build_connection_bar()

        body = ttk.Frame(self.root)
        body.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=6)
        self._build_image_panel(body)
        self._build_side_panel(body)

        self._build_control_bar()
        self._build_log_pane()

    def _build_connection_bar(self) -> None:
        bar = ttk.Frame(self.root)
        bar.pack(side=tk.TOP, fill=tk.X, padx=6, pady=(6, 4))

        ttk.Label(bar, text="Port").pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(bar, textvariable=self.port_var, width=46, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(4, 2))
        ttk.Button(bar, text="Refresh", width=8, command=self.refresh_ports).pack(side=tk.LEFT)

        ttk.Label(bar, text="Baud").pack(side=tk.LEFT, padx=(10, 2))
        self.baud_var = tk.StringVar(value=str(self.args.baud))
        ttk.Combobox(
            bar,
            textvariable=self.baud_var,
            width=9,
            state="readonly",
            values=("115200", "230400", "460800", "921600"),
        ).pack(side=tk.LEFT)

        self.connect_btn = ttk.Button(bar, text="Connect", width=12, command=self.toggle_connection)
        self.connect_btn.pack(side=tk.LEFT, padx=(10, 0))

        self.status_var = tk.StringVar(value="idle")
        ttk.Label(bar, textvariable=self.status_var, style="Stat.TLabel").pack(side=tk.LEFT, padx=12)

        self.refresh_ports()

    def _build_image_panel(self, parent: ttk.Frame) -> None:
        holder = ttk.Frame(parent)
        holder.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        size = FIGURE_SIZES[self.args.size]
        self.fig_img = Figure(figsize=size, dpi=100, facecolor=BG)
        self.ax_img = self.fig_img.add_subplot(111)
        self.ax_img.set_facecolor(BG)
        self.ax_img.set_xticks([])
        self.ax_img.set_yticks([])
        for spine in self.ax_img.spines.values():
            spine.set_color("#555555")

        blank = np.ma.masked_all((proto.ROWS, proto.COLS), dtype=np.float32)
        self.im = self.ax_img.imshow(
            blank,
            cmap=mlx_palette.get_cmap(self.args.cmap),
            interpolation="bicubic",
            origin="upper",
            vmin=20.0,
            vmax=35.0,
        )
        self.cbar = self.fig_img.colorbar(self.im, ax=self.ax_img, fraction=0.046, pad=0.02)
        self.cbar.ax.yaxis.set_tick_params(color=FG, labelcolor=FG)
        self.cbar.outline.set_edgecolor("#555555")

        (self.min_marker,) = self.ax_img.plot(
            [], [], marker="v", markersize=8, color="#7fd7ff", linestyle="none", label="min"
        )
        (self.max_marker,) = self.ax_img.plot(
            [], [], marker="^", markersize=8, color="#ff5f5f", linestyle="none", label="max"
        )
        (self.probe_marks,) = self.ax_img.plot(
            [], [], marker="o", markersize=9, markerfacecolor="none",
            markeredgecolor=ACCENT, markeredgewidth=1.6, linestyle="none",
        )
        (self.bad_marks,) = self.ax_img.plot(
            [], [], marker="s", markersize=5, markerfacecolor="none",
            markeredgecolor="#909090", markeredgewidth=1.0, linestyle="none",
        )
        self._probe_labels: list = []

        self.roi_rect = Rectangle(
            (0, 0), 0, 0, fill=False, edgecolor="#ffd166", linewidth=1.4, linestyle="--"
        )
        self.roi_rect.set_visible(False)
        self.ax_img.add_patch(self.roi_rect)

        self.title_text = self.ax_img.set_title("waiting for frames", color=FG, fontsize=10)
        self.fig_img.tight_layout()

        self.canvas = FigureCanvasTkAgg(self.fig_img, master=holder)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.canvas.mpl_connect("motion_notify_event", self._on_motion)
        self.canvas.mpl_connect("button_press_event", self._on_press)
        self.canvas.mpl_connect("button_release_event", self._on_release)
        self.canvas.mpl_connect("axes_leave_event", self._on_leave)

    def _build_side_panel(self, parent: ttk.Frame) -> None:
        side = ttk.Frame(parent, width=300)
        side.pack(side=tk.LEFT, fill=tk.Y, padx=(8, 0))
        side.pack_propagate(False)

        stats = ttk.Labelframe(side, text="Pixel statistics")
        stats.pack(side=tk.TOP, fill=tk.X)
        for key, label in (
            ("min", "min"),
            ("max", "max"),
            ("mean", "mean"),
            ("median", "median"),
            ("std", "std dev"),
            ("pct", "p2 / p98"),
            ("span", "span"),
            ("centre", "centre 4x4"),
            ("cursor", "cursor"),
            ("roi", "ROI"),
            ("probes", "probes"),
        ):
            self._stat_row(stats, key, label)

        board = ttk.Labelframe(side, text="Board")
        board.pack(side=tk.TOP, fill=tk.X, pady=(8, 0))
        for key, label in (
            ("ambient", "ambient"),
            ("humidity", "humidity"),
            ("rate", "page rate"),
            ("fps", "frames/s"),
            ("adc", "ADC"),
            ("mode", "read mode"),
            ("emis", "emissivity"),
            ("frame", "frame #"),
            ("uptime", "board uptime"),
            ("errs", "read errors"),
            ("invalid", "invalid px"),
            ("fw", "firmware"),
            ("serial", "MLX serial"),
            ("link", "link"),
        ):
            self._stat_row(board, key, label)

        hist = ttk.Labelframe(side, text="Histogram")
        hist.pack(side=tk.TOP, fill=tk.BOTH, expand=True, pady=(8, 0))
        self.fig_hist = Figure(figsize=(3.0, 1.7), dpi=100, facecolor=BG)
        self.ax_hist = self.fig_hist.add_subplot(111)
        self.ax_hist.set_facecolor("#141414")
        self.ax_hist.tick_params(colors=FG, labelsize=7)
        for spine in self.ax_hist.spines.values():
            spine.set_color("#555555")
        self.hist_patch = self.ax_hist.stairs(
            np.zeros(32), np.arange(33), fill=True, color=ACCENT, alpha=0.85
        )
        self.fig_hist.tight_layout()
        self.hist_canvas = FigureCanvasTkAgg(self.fig_hist, master=hist)
        self.hist_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _stat_row(self, parent: ttk.Widget, key: str, label: str) -> None:
        row = ttk.Frame(parent)
        row.pack(side=tk.TOP, fill=tk.X, padx=6, pady=1)
        ttk.Label(row, text=label, width=12, style="StatKey.TLabel").pack(side=tk.LEFT)
        var = tk.StringVar(value="-")
        ttk.Label(row, textvariable=var, style="Stat.TLabel", anchor="w").pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )
        self._stat_vars[key] = var

    def _build_control_bar(self) -> None:
        wrap = ttk.Frame(self.root)
        wrap.pack(side=tk.TOP, fill=tk.X, padx=6, pady=(6, 0))

        # --- row 1: display
        r1 = ttk.Frame(wrap)
        r1.pack(side=tk.TOP, fill=tk.X, pady=2)

        ttk.Label(r1, text="Colormap").pack(side=tk.LEFT)
        self.cmap_var = tk.StringVar(value=self.args.cmap)
        cb = ttk.Combobox(r1, textvariable=self.cmap_var, width=10, state="readonly",
                          values=mlx_palette.COLORMAP_NAMES)
        cb.pack(side=tk.LEFT, padx=(4, 10))
        cb.bind("<<ComboboxSelected>>", lambda _e: self._redraw())

        ttk.Label(r1, text="Interpolation").pack(side=tk.LEFT)
        self.interp_var = tk.StringVar(value="bicubic")
        ib = ttk.Combobox(r1, textvariable=self.interp_var, width=10, state="readonly",
                          values=INTERPOLATIONS)
        ib.pack(side=tk.LEFT, padx=(4, 10))
        ib.bind("<<ComboboxSelected>>", lambda _e: self._redraw())

        self.flipx_var = tk.BooleanVar(value=self.args.flip_x)
        self.flipy_var = tk.BooleanVar(value=self.args.flip_y)
        ttk.Checkbutton(r1, text="Flip X", variable=self.flipx_var,
                        command=self._redraw).pack(side=tk.LEFT, padx=(0, 6))
        ttk.Checkbutton(r1, text="Flip Y", variable=self.flipy_var,
                        command=self._redraw).pack(side=tk.LEFT, padx=(0, 12))

        self.fill_bad_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(r1, text="Fill bad px", variable=self.fill_bad_var,
                        command=self._redraw).pack(side=tk.LEFT, padx=(0, 12))

        ttk.Label(r1, text="Units").pack(side=tk.LEFT)
        self.units_var = tk.StringVar(value=self.args.units)
        for unit in ("C", "F"):
            ttk.Radiobutton(r1, text=f"°{unit}", value=unit, variable=self.units_var,
                            command=self._on_units_change).pack(side=tk.LEFT, padx=2)

        # --- row 2: range
        r2 = ttk.Frame(wrap)
        r2.pack(side=tk.TOP, fill=tk.X, pady=2)

        ttk.Label(r2, text="Range").pack(side=tk.LEFT)
        self.range_mode_var = tk.StringVar(value="auto")
        ttk.Radiobutton(r2, text="Auto", value="auto", variable=self.range_mode_var,
                        command=self._on_range_mode).pack(side=tk.LEFT, padx=(4, 2))
        ttk.Radiobutton(r2, text="Manual", value="manual", variable=self.range_mode_var,
                        command=self._on_range_mode).pack(side=tk.LEFT, padx=(0, 8))

        self.robust_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            r2, text="Robust (p2-p98)", variable=self.robust_var, command=self._redraw
        ).pack(side=tk.LEFT, padx=(0, 10))

        ttk.Label(r2, text="min").pack(side=tk.LEFT)
        self.vmin_var = tk.StringVar(value="20")
        self.vmin_entry = ttk.Entry(r2, textvariable=self.vmin_var, width=7)
        self.vmin_entry.pack(side=tk.LEFT, padx=(2, 8))
        ttk.Label(r2, text="max").pack(side=tk.LEFT)
        self.vmax_var = tk.StringVar(value="35")
        self.vmax_entry = ttk.Entry(r2, textvariable=self.vmax_var, width=7)
        self.vmax_entry.pack(side=tk.LEFT, padx=(2, 8))
        ttk.Button(r2, text="Apply range", command=self._redraw).pack(side=tk.LEFT)
        ttk.Button(r2, text="Grab current", command=self._grab_range).pack(side=tk.LEFT, padx=6)
        self._on_range_mode()

        # --- row 3: board + actions
        r3 = ttk.Frame(wrap)
        r3.pack(side=tk.TOP, fill=tk.X, pady=2)

        ttk.Label(r3, text="Board  rate").pack(side=tk.LEFT)
        self.rate_var = tk.StringVar(value="8 Hz")
        ttk.Combobox(r3, textvariable=self.rate_var, width=7, state="readonly",
                     values=[f"{hz:g} Hz" for hz in proto.REFRESH_HZ]).pack(side=tk.LEFT, padx=(4, 8))

        ttk.Label(r3, text="ADC").pack(side=tk.LEFT)
        self.adc_var = tk.StringVar(value="18 bit")
        ttk.Combobox(r3, textvariable=self.adc_var, width=7, state="readonly",
                     values=[f"{b} bit" for b in proto.RESOLUTION_BITS]).pack(side=tk.LEFT, padx=(4, 8))

        ttk.Label(r3, text="Mode").pack(side=tk.LEFT)
        self.bmode_var = tk.StringVar(value="chess")
        ttk.Combobox(r3, textvariable=self.bmode_var, width=12, state="readonly",
                     values=list(proto.MODE_NAMES)).pack(side=tk.LEFT, padx=(4, 8))

        ttk.Button(r3, text="Apply to board", command=self._apply_board).pack(side=tk.LEFT)
        ttk.Button(r3, text="Stream on/off", command=lambda: self._send("s")).pack(side=tk.LEFT, padx=6)

        ttk.Separator(r3, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=10)

        self.pause_btn = ttk.Button(r3, text="Freeze view", command=self._toggle_freeze)
        self.pause_btn.pack(side=tk.LEFT)
        ttk.Button(r3, text="Snapshot", command=self._snapshot).pack(side=tk.LEFT, padx=6)
        self.record_btn = ttk.Button(r3, text="Record CSV", command=self._toggle_record)
        self.record_btn.pack(side=tk.LEFT)
        ttk.Button(r3, text="Clear probes", command=self._clear_probes).pack(side=tk.LEFT, padx=6)

    def _build_log_pane(self) -> None:
        frame = ttk.Labelframe(self.root, text="Device log")
        frame.pack(side=tk.TOP, fill=tk.BOTH, padx=6, pady=6)
        self.log_text = scrolledtext.ScrolledText(
            frame, height=7, bg="#141414", fg="#cccccc", insertbackground=FG,
            font=("Consolas", 9), relief=tk.FLAT, wrap=tk.NONE,
        )
        self.log_text.pack(fill=tk.BOTH, expand=True)
        self.log_text.configure(state=tk.DISABLED)
        self.log_text.tag_configure("WARN", foreground="#ffd166")
        self.log_text.tag_configure("ERROR", foreground="#ff6b6b")
        self.log_text.tag_configure("APP", foreground=ACCENT)

    # ------------------------------------------------------------ plumbing
    def _log(self, text: str, tag: str = "") -> None:
        stamp = datetime.now().strftime("%H:%M:%S")
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, f"{stamp}  {text}\n", tag)

        # keep the pane bounded, otherwise a long bench session eats memory
        lines = int(self.log_text.index("end-1c").split(".")[0])
        if lines > LOG_MAX_LINES:
            self.log_text.delete("1.0", f"{lines - LOG_MAX_LINES}.0")

        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def refresh_ports(self) -> None:
        self._ports = sources.list_ports()
        labels = [p.label for p in self._ports]
        self.port_combo.configure(values=labels)
        if self.port_var.get() not in labels and labels:
            self.port_var.set(labels[0])

    def _selected_device(self) -> str | None:
        label = self.port_var.get()
        for choice in self._ports:
            if choice.label == label:
                return choice.device
        return None

    def _autostart(self) -> None:
        if self.args.replay:
            self._start_source(
                sources.ReplaySource(
                    self.queue, Path(self.args.replay), fps=self.args.replay_fps, loop=self.args.loop
                )
            )
        elif self.args.simulate:
            self._start_source(sources.SimulatedSource(self.queue, glitch=self.args.glitch))
        elif self.args.port:
            self._start_source(
                sources.SerialSource(
                    self.queue, self.args.port, int(self.args.baud),
                    raw_tee=Path(self.args.record_raw) if self.args.record_raw else None,
                )
            )

    def toggle_connection(self) -> None:
        if self.source is not None:
            self._stop_source()
            return

        device = self._selected_device()
        if device is None:
            messagebox.showwarning(APP_TITLE, "No port selected.")
            return

        if device == sources.SIMULATOR_LABEL:
            self._start_source(sources.SimulatedSource(self.queue, glitch=self.args.glitch))
            return

        try:
            baud = int(self.baud_var.get())
        except ValueError:
            baud = 115200

        self._start_source(
            sources.SerialSource(
                self.queue, device, baud,
                raw_tee=Path(self.args.record_raw) if self.args.record_raw else None,
            )
        )

    def _start_source(self, source: sources.BaseSource) -> None:
        self._stop_source()
        self.frames_seen = 0
        self._frame_times.clear()
        self.info = None
        self.source = source
        source.start()
        self.connect_btn.configure(text="Disconnect")
        self._log(f"connecting to {source.display_name}", "APP")

    def _stop_source(self) -> None:
        if self.source is None:
            return
        self.source.stop()
        self.source = None
        self.connect_btn.configure(text="Connect")
        self.status_var.set("idle")

    def _send(self, command: str) -> None:
        if self.source is None:
            self._log("not connected - command ignored", "WARN")
            return
        if not self.source.send_command(command):
            self._log(f"source does not accept commands ('{command}')", "WARN")

    def _apply_board(self) -> None:
        rate_names = [f"{hz:g} Hz" for hz in proto.REFRESH_HZ]
        adc_names = [f"{b} bit" for b in proto.RESOLUTION_BITS]
        try:
            self._send(f"r {rate_names.index(self.rate_var.get())}")
            self._send(f"a {adc_names.index(self.adc_var.get())}")
            self._send(f"m {list(proto.MODE_NAMES).index(self.bmode_var.get())}")
        except ValueError:
            self._log("could not map a board control to a command code", "ERROR")

    # ----------------------------------------------------------- main loop
    def _poll_queue(self) -> None:
        newest: proto.ThermalFrame | None = None

        while True:
            try:
                record = self.queue.get_nowait()
            except queue.Empty:
                break

            if isinstance(record, proto.ThermalFrame):
                self.frames_seen += 1
                self._frame_times.append(time.monotonic())
                newest = record
                if self.recorder is not None:
                    self.recorder.write(record)
            elif isinstance(record, proto.DeviceInfo):
                self._apply_info(record)
            elif isinstance(record, proto.DeviceLog):
                tag = {proto.LOG_WARN: "WARN", proto.LOG_ERROR: "ERROR"}.get(record.level, "")
                self._log(f"[{record.level_name}] {record.text}", tag)
            elif isinstance(record, proto.SourceEvent):
                self._log(record.text, "ERROR" if record.is_error else "APP")

        if newest is not None:
            self.latest = newest
            if not self.display_paused:
                self._render(newest)

        self._update_status()
        self._poll_handle = self.root.after(POLL_MS, self._poll_queue)

    def _apply_info(self, info: proto.DeviceInfo) -> None:
        self.info = info
        self._stat_vars["fw"].set(info.fw_version)
        self._stat_vars["serial"].set(info.serial_hex)
        # reflect what the board actually has, so the dropdowns are not a lie
        if 0 <= info.refresh_code < len(proto.REFRESH_HZ):
            self.rate_var.set(f"{proto.REFRESH_HZ[info.refresh_code]:g} Hz")
        if 0 <= info.resolution_code < len(proto.RESOLUTION_BITS):
            self.adc_var.set(f"{proto.RESOLUTION_BITS[info.resolution_code]} bit")
        if 0 <= info.mode_code < len(proto.MODE_NAMES):
            self.bmode_var.set(proto.MODE_NAMES[info.mode_code])
        self._log(
            f"INFO fw={info.fw_version} serial={info.serial_hex} "
            f"{proto.refresh_name(info.refresh_code)} {proto.resolution_name(info.resolution_code)} "
            f"{proto.mode_name(info.mode_code)} i2c={info.i2c_khz}kHz "
            f"streaming={'yes' if info.streaming else 'no'}",
            "APP",
        )

    def _fps(self) -> float:
        if len(self._frame_times) < 2:
            return 0.0
        span = self._frame_times[-1] - self._frame_times[0]
        return (len(self._frame_times) - 1) / span if span > 0 else 0.0

    def _update_status(self) -> None:
        if self.source is None:
            self.status_var.set("idle")
            self._stat_vars["link"].set("-")
            return

        parser = self.source.parser
        self.status_var.set(
            f"{self._fps():5.2f} fps   {self.frames_seen} frames   "
            f"crc err {parser.crc_errors}   resync {parser.resyncs}   "
            f"{self.source.bytes_read / 1024.0:.0f} KiB"
        )
        self._stat_vars["fps"].set(f"{self._fps():.2f}")
        self._stat_vars["link"].set(
            f"{self.source.display_name}  drop {parser.bytes_discarded} B"
        )

    # -------------------------------------------------------------- render
    def _units(self) -> str:
        return self.units_var.get()

    def _to_units(self, values):
        """degC -> display units. Works on scalars and masked arrays alike."""
        if self._units() == "F":
            return values * 9.0 / 5.0 + 32.0
        return values

    def _fmt(self, value: float | None, digits: int = 1) -> str:
        if value is None or not np.isfinite(value):
            return "-"
        return f"{value:.{digits}f} °{self._units()}"

    @staticmethod
    def _fill_bad_pixels(arr: np.ma.MaskedArray) -> np.ndarray:
        """Replace masked pixels with the mean of their valid 4-neighbours.

        Without this a single dead pixel turns into a 4-pixel block: matplotlib
        resamples the mask along with the data, and a bicubic kernel spans four
        input pixels, so every output pixel whose kernel touches the dead one goes
        bad too. Statistics are always taken from the unfilled array, so this only
        affects what you see, never what you read.
        """
        filled = arr.filled(np.nan).astype(np.float64)
        bad = ~np.isfinite(filled)
        if not bad.any():
            return filled

        padded = np.pad(filled, 1, mode="constant", constant_values=np.nan)
        neighbours = np.stack(
            (padded[:-2, 1:-1], padded[2:, 1:-1], padded[1:-1, :-2], padded[1:-1, 2:])
        )
        valid = np.isfinite(neighbours)
        count = valid.sum(axis=0)
        total = np.where(valid, neighbours, 0.0).sum(axis=0)
        estimate = np.divide(total, count, out=np.full_like(total, np.nan), where=count > 0)

        # a dead pixel surrounded by dead pixels falls back to the frame median
        fallback = float(np.median(filled[~bad])) if (~bad).any() else 0.0
        estimate = np.where(np.isfinite(estimate), estimate, fallback)

        out = filled.copy()
        out[bad] = estimate[bad]
        return out

    def _flip_array(self, arr):
        if self.flipx_var.get():
            arr = arr[:, ::-1]
        if self.flipy_var.get():
            arr = arr[::-1, :]
        return arr

    def _flip_rc(self, row: int, col: int) -> tuple[int, int]:
        """Sensor (row, col) <-> displayed (row, col). The mapping is its own inverse."""
        if self.flipx_var.get():
            col = proto.COLS - 1 - col
        if self.flipy_var.get():
            row = proto.ROWS - 1 - row
        return row, col

    def _on_units_change(self) -> None:
        # the manual range entries are in display units, so convert them across
        if self.range_mode_var.get() == "manual":
            for var in (self.vmin_var, self.vmax_var):
                try:
                    value = float(var.get())
                except ValueError:
                    continue
                var.set(
                    f"{value * 9.0 / 5.0 + 32.0:.1f}" if self._units() == "F"
                    else f"{(value - 32.0) * 5.0 / 9.0:.1f}"
                )
        self._redraw()

    def _on_range_mode(self) -> None:
        manual = self.range_mode_var.get() == "manual"
        state = tk.NORMAL if manual else tk.DISABLED
        self.vmin_entry.configure(state=state)
        self.vmax_entry.configure(state=state)
        self._redraw()

    def _grab_range(self) -> None:
        """Freeze the current auto range into the manual boxes."""
        vmin, vmax = self.im.get_clim()
        self.vmin_var.set(f"{vmin:.1f}")
        self.vmax_var.set(f"{vmax:.1f}")
        self.range_mode_var.set("manual")
        self._on_range_mode()

    def _redraw(self) -> None:
        if self.latest is not None:
            self._render(self.latest)

    def _clim(self, stats: proto.FrameStats) -> tuple[float, float]:
        if self.range_mode_var.get() == "manual":
            try:
                vmin, vmax = float(self.vmin_var.get()), float(self.vmax_var.get())
            except ValueError:
                vmin, vmax = stats.minimum, stats.maximum
        elif self.robust_var.get():
            vmin, vmax = stats.p2, stats.p98
        else:
            vmin, vmax = stats.minimum, stats.maximum

        if not np.isfinite(vmin) or not np.isfinite(vmax) or vmax - vmin < 0.25:
            centre = vmin if np.isfinite(vmin) else 25.0
            vmin, vmax = centre - 1.0, centre + 1.0
        return vmin, vmax

    def _render(self, frame: proto.ThermalFrame) -> None:
        native = self._to_units(frame.temps)          # sensor orientation, display units
        stats = proto.frame_stats(native)

        if stats is None:
            self.title_text.set_text("frame is entirely invalid pixels")
            self.canvas.draw_idle()
            return

        shown = self._fill_bad_pixels(native) if self.fill_bad_var.get() else native
        self.im.set_data(self._flip_array(shown))
        self.im.set_cmap(mlx_palette.get_cmap(self.cmap_var.get()))
        self.im.set_interpolation(self.interp_var.get())
        vmin, vmax = self._clim(stats)
        self.im.set_clim(vmin, vmax)
        self.cbar.set_label(f"°{self._units()}", color=FG)

        # min / max markers, in displayed coordinates
        min_row, min_col = self._flip_rc(stats.min_row, stats.min_col)
        max_row, max_col = self._flip_rc(stats.max_row, stats.max_col)
        self.min_marker.set_data([min_col], [min_row])
        self.max_marker.set_data([max_col], [max_row])

        # ring every invalid pixel so a filled one is still obviously not a reading
        bad_rows, bad_cols = np.nonzero(np.ma.getmaskarray(native))
        if bad_rows.size:
            flipped = [self._flip_rc(int(r), int(c)) for r, c in zip(bad_rows, bad_cols)]
            self.bad_marks.set_data([c for _, c in flipped], [r for r, _ in flipped])
        else:
            self.bad_marks.set_data([], [])

        self._render_probes(native)
        self._render_roi(native)
        self._render_histogram(native, vmin, vmax)
        self._render_stats(frame, stats, native)

        flag_note = ""
        if frame.had_read_errors:
            flag_note += "  [read errors]"
        if frame.ambient_stale:
            flag_note += "  [no ambient]"
        self.title_text.set_text(
            f"frame {frame.frame_no}   {stats.minimum:.1f} - {stats.maximum:.1f} "
            f"°{self._units()}{flag_note}"
        )

        self.canvas.draw_idle()

    def _render_probes(self, native) -> None:
        for label in self._probe_labels:
            label.remove()
        self._probe_labels.clear()

        if not self.probes:
            self.probe_marks.set_data([], [])
            self._stat_vars["probes"].set("-")
            return

        xs, ys, parts = [], [], []
        for idx, (row, col) in enumerate(self.probes, start=1):
            drow, dcol = self._flip_rc(row, col)
            xs.append(dcol)
            ys.append(drow)
            value = native[row, col]
            text = "masked" if value is np.ma.masked else f"{float(value):.1f}"
            parts.append(f"P{idx} {text}")
            self._probe_labels.append(
                self.ax_img.annotate(
                    f"P{idx}", (dcol, drow), xytext=(4, 4), textcoords="offset points",
                    color=ACCENT, fontsize=8,
                )
            )

        self.probe_marks.set_data(xs, ys)
        self._stat_vars["probes"].set("  ".join(parts))

    def _render_roi(self, native) -> None:
        if self.roi is None:
            self.roi_rect.set_visible(False)
            self._stat_vars["roi"].set("drag on the image")
            return

        r0, c0, r1, c1 = self.roi
        block = native[r0 : r1 + 1, c0 : c1 + 1]

        # the rectangle lives in displayed coordinates
        d0 = self._flip_rc(r0, c0)
        d1 = self._flip_rc(r1, c1)
        top, left = min(d0[0], d1[0]), min(d0[1], d1[1])
        self.roi_rect.set_bounds(left - 0.5, top - 0.5, abs(c1 - c0) + 1, abs(r1 - r0) + 1)
        self.roi_rect.set_visible(True)

        if block.count() == 0:
            self._stat_vars["roi"].set("no valid pixels")
            return

        self._stat_vars["roi"].set(
            f"{block.count()}px  {float(block.min()):.1f}/"
            f"{float(block.mean()):.1f}/{float(block.max()):.1f}"
        )

    def _render_histogram(self, native, vmin: float, vmax: float) -> None:
        flat = native.compressed()
        if flat.size == 0:
            return
        counts, edges = np.histogram(flat, bins=32, range=(vmin, vmax))
        self.hist_patch.set_data(values=counts, edges=edges)
        self.ax_hist.set_xlim(vmin, vmax)
        self.ax_hist.set_ylim(0, max(1, counts.max() * 1.1))
        self.hist_canvas.draw_idle()

    def _render_stats(self, frame: proto.ThermalFrame, stats: proto.FrameStats, native) -> None:
        v = self._stat_vars
        unit = f"°{self._units()}"

        v["min"].set(f"{stats.minimum:7.2f} {unit}   c{stats.min_col:2d} r{stats.min_row:2d}")
        v["max"].set(f"{stats.maximum:7.2f} {unit}   c{stats.max_col:2d} r{stats.max_row:2d}")
        v["mean"].set(f"{stats.mean:7.2f} {unit}")
        v["median"].set(f"{stats.median:7.2f} {unit}")
        v["std"].set(f"{stats.std:7.2f}")
        v["pct"].set(f"{stats.p2:.2f} / {stats.p98:.2f}")
        v["span"].set(f"{stats.span:7.2f}")
        v["centre"].set(f"{stats.centre_box:7.2f} {unit}")

        if self.cursor_rc is None:
            v["cursor"].set("hover the image")
        else:
            row, col = self.cursor_rc
            value = native[row, col]
            text = "masked" if value is np.ma.masked else f"{float(value):.2f} {unit}"
            v["cursor"].set(f"c{col:2d} r{row:2d}   {text}")

        ambient = frame.ambient_c
        v["ambient"].set(
            "unavailable" if ambient is None else self._fmt(float(self._to_units(ambient)), 2)
        )
        v["humidity"].set(
            "unavailable" if frame.humidity_pct is None else f"{frame.humidity_pct:.1f} %"
        )
        v["rate"].set(f"{proto.refresh_name(frame.refresh_code)}  (pages)")
        v["adc"].set(proto.resolution_name(frame.resolution_code))
        v["mode"].set(proto.mode_name(frame.mode_code))
        v["emis"].set(f"{frame.emissivity:.2f}")
        v["frame"].set(str(frame.frame_no))
        secs = frame.device_ms // 1000
        v["uptime"].set(f"{secs // 3600:02d}:{secs % 3600 // 60:02d}:{secs % 60:02d}")
        v["errs"].set(str(frame.read_errors))
        v["invalid"].set(f"{frame.invalid_pixels}  ({stats.valid} valid)")

    # ------------------------------------------------------------- mouse
    def _event_rc(self, event) -> tuple[int, int] | None:
        if event.inaxes is not self.ax_img or event.xdata is None or event.ydata is None:
            return None
        dcol = int(np.clip(round(event.xdata), 0, proto.COLS - 1))
        drow = int(np.clip(round(event.ydata), 0, proto.ROWS - 1))
        return self._flip_rc(drow, dcol)   # back to sensor space

    def _on_motion(self, event) -> None:
        rc = self._event_rc(event)
        if rc is None:
            return
        self.cursor_rc = rc

        if self._drag_start is not None and event.xdata is not None:
            r0, c0 = self._drag_start_rc
            self.roi = self._normalise_roi(r0, c0, rc[0], rc[1])

        if self.latest is not None and self.display_paused:
            self._redraw()   # frozen view still needs to follow the cursor

    def _on_leave(self, _event) -> None:
        self.cursor_rc = None

    def _on_press(self, event) -> None:
        if event.button != 1:
            return
        rc = self._event_rc(event)
        if rc is None:
            return
        self._drag_start = (event.xdata, event.ydata)
        self._drag_start_rc = rc

    def _on_release(self, event) -> None:
        if self._drag_start is None or event.button != 1:
            return

        start = self._drag_start
        self._drag_start = None
        rc = self._event_rc(event)
        if rc is None:
            return

        moved = (
            event.xdata is not None
            and (abs(event.xdata - start[0]) >= 1.0 or abs(event.ydata - start[1]) >= 1.0)
        )

        if moved:
            r0, c0 = self._drag_start_rc
            self.roi = self._normalise_roi(r0, c0, rc[0], rc[1])
            self._log(f"ROI set to rows {self.roi[0]}-{self.roi[2]} cols {self.roi[1]}-{self.roi[3]}", "APP")
        else:
            if len(self.probes) >= MAX_PROBES:
                self.probes.pop(0)
            self.probes.append(rc)

        self._redraw()

    @staticmethod
    def _normalise_roi(r0: int, c0: int, r1: int, c1: int) -> tuple[int, int, int, int]:
        return min(r0, r1), min(c0, c1), max(r0, r1), max(c0, c1)

    def _clear_probes(self) -> None:
        self.probes.clear()
        self.roi = None
        self._redraw()

    # ------------------------------------------------------------ actions
    def _toggle_freeze(self) -> None:
        self.display_paused = not self.display_paused
        self.pause_btn.configure(text="Resume view" if self.display_paused else "Freeze view")
        self._log(f"display {'frozen' if self.display_paused else 'live'}", "APP")

    def _snapshot(self) -> None:
        if self.latest is None:
            messagebox.showinfo(APP_TITLE, "No frame to save yet.")
            return

        CAPTURE_DIR.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        png = CAPTURE_DIR / f"mlx_{stamp}.png"
        grid = CAPTURE_DIR / f"mlx_{stamp}.csv"

        self.fig_img.savefig(png, dpi=150, facecolor=BG)
        np.savetxt(
            grid,
            self.latest.temps.filled(np.nan),
            fmt="%.2f",
            delimiter=",",
            header=f"MLX90640 frame {self.latest.frame_no}, degC, {proto.ROWS} rows x {proto.COLS} cols",
        )
        self._log(f"saved {png.name} and {grid.name}", "APP")

    def _toggle_record(self) -> None:
        if self.recorder is not None:
            frames, path = self.recorder.frames, self.recorder.path
            self.recorder.close()
            self.recorder = None
            self.record_btn.configure(text="Record CSV")
            self._log(f"recorded {frames} frames to {path.name}", "APP")
            return

        CAPTURE_DIR.mkdir(parents=True, exist_ok=True)
        default = f"mlx_{datetime.now().strftime('%Y%m%d_%H%M%S')}_stream.csv"
        path = filedialog.asksaveasfilename(
            parent=self.root,
            title="Record frames to CSV",
            initialdir=str(CAPTURE_DIR),
            initialfile=default,
            defaultextension=".csv",
            filetypes=[("CSV", "*.csv")],
        )
        if not path:
            return

        try:
            self.recorder = CsvRecorder(Path(path), proto.ROWS, proto.COLS)
        except OSError as exc:
            messagebox.showerror(APP_TITLE, f"Could not open {path}:\n{exc}")
            return

        self.record_btn.configure(text="Stop recording")
        self._log(f"recording to {Path(path).name}", "APP")

    def on_close(self) -> None:
        # cancel the queue poll first, or Tk complains about an "invalid command
        # name" when the pending after() fires against a destroyed interpreter
        if self._poll_handle is not None:
            self.root.after_cancel(self._poll_handle)
            self._poll_handle = None
        self._stop_source()
        if self.recorder is not None:
            self.recorder.close()
            self.recorder = None
        self.root.destroy()


# ==========================================================================
# selftest
# ==========================================================================
def selftest() -> int:
    """Headless protocol checks. Returns a process exit code."""
    checks: list[tuple[str, bool, str]] = []

    def check(name: str, ok: bool, detail: str = "") -> None:
        checks.append((name, bool(ok), detail))

    # --- CRC against the standard CCITT-FALSE test vector
    crc = proto.crc16_ccitt(b"123456789")
    check("crc16_ccitt(\"123456789\") == 0x29B1", crc == 0x29B1, f"got 0x{crc:04X}")

    # --- struct sizes match the firmware's #defines
    check("FRAME payload is 1560 bytes", proto.FRAME_PAYLOAD_BYTES == 1560,
          str(proto.FRAME_PAYLOAD_BYTES))
    check("INFO payload is 24 bytes", proto.INFO_PAYLOAD_BYTES == 24)

    # --- golden header, transcribed by hand from the .ino packing code:
    #     magic, msgType FRAME, version 1, payloadLen 1560 = 0x0618 little endian
    rng = np.random.default_rng(7)
    scene = 20.0 + rng.random((proto.ROWS, proto.COLS)) * 15.0
    raw = proto.pack_frame(scene, frame_no=42, device_ms=123456, ambient_c=23.75,
                           humidity_pct=41.5, refresh_code=4, resolution_code=2, mode_code=1)
    check("golden FRAME header bytes", raw[:6] == b"\xaa\x55\x01\x01\x18\x06", raw[:6].hex(" "))
    check("FRAME record is 1568 bytes on the wire", len(raw) == 1568, str(len(raw)))

    # --- round trip every descriptor field
    parser = proto.FrameParser()
    records = parser.feed(raw)
    ok = len(records) == 1 and isinstance(records[0], proto.ThermalFrame)
    check("one FRAME decoded", ok, f"{len(records)} records")
    if ok:
        f: proto.ThermalFrame = records[0]
        check("frame_no", f.frame_no == 42, str(f.frame_no))
        check("device_ms", f.device_ms == 123456, str(f.device_ms))
        check("dimensions", (f.rows, f.cols) == (proto.ROWS, proto.COLS), f"{f.rows}x{f.cols}")
        check("ambient", abs(f.ambient_c - 23.75) < 0.005, str(f.ambient_c))
        check("humidity", abs(f.humidity_pct - 41.5) < 0.005, str(f.humidity_pct))
        check("emissivity", abs(f.emissivity - 0.95) < 1e-9, str(f.emissivity))
        check("mode/refresh/resolution codes",
              (f.mode_code, f.refresh_code, f.resolution_code) == (1, 4, 2))
        check("no invalid pixels", f.invalid_pixels == 0, str(f.invalid_pixels))
        # centi-degC quantisation means 0.005 is the tightest we can assert
        err = float(np.abs(f.temps.filled(np.nan) - scene).max())
        check("pixels round trip within quantisation", err <= 0.005, f"max err {err:.6f}")

    # --- NaN pixels become masked and are counted
    scene_bad = scene.copy()
    scene_bad[3, 4] = np.nan
    scene_bad[10, 20] = np.inf
    rec = proto.FrameParser().feed(proto.pack_frame(scene_bad))
    ok = len(rec) == 1
    check("frame with bad pixels decodes", ok)
    if ok:
        fb: proto.ThermalFrame = rec[0]
        check("invalid pixels counted", fb.invalid_pixels == 2, str(fb.invalid_pixels))
        check("invalid pixels masked", bool(fb.temps.mask[3, 4] and fb.temps.mask[10, 20]))
        check("stats ignore masked pixels", proto.frame_stats(fb.temps).valid == proto.NPIX - 2)

    # --- INFO and LOG round trip
    rec = proto.FrameParser().feed(proto.pack_info(fw_version="MLXT1.00", i2c_khz=400))
    ok = len(rec) == 1 and isinstance(rec[0], proto.DeviceInfo)
    check("INFO decodes", ok)
    if ok:
        info: proto.DeviceInfo = rec[0]
        check("INFO fw version", info.fw_version == "MLXT1.00", info.fw_version)
        check("INFO serial hex", info.serial_hex == "123456789ABC", info.serial_hex)
        check("INFO i2c khz", info.i2c_khz == 400, str(info.i2c_khz))

    rec = proto.FrameParser().feed(proto.pack_log("hello bench", proto.LOG_WARN))
    ok = len(rec) == 1 and isinstance(rec[0], proto.DeviceLog)
    check("LOG decodes", ok)
    if ok:
        log: proto.DeviceLog = rec[0]
        check("LOG text", log.text == "hello bench", log.text)
        check("LOG level", log.level == proto.LOG_WARN)

    # --- records split across arbitrary read boundaries
    parser = proto.FrameParser()
    stream = proto.pack_log("a") + raw + proto.pack_info()
    got = []
    for i in range(0, len(stream), 7):     # deliberately not a record boundary
        got.extend(parser.feed(stream[i : i + 7]))
    check("3 records survive 7-byte reads", len(got) == 3, f"{len(got)} records")

    # --- one byte at a time is the pathological case
    parser = proto.FrameParser()
    got = []
    for byte in stream:
        got.extend(parser.feed(bytes((byte,))))
    check("3 records survive 1-byte reads", len(got) == 3, f"{len(got)} records")

    # --- leading garbage, including a false magic, resyncs
    parser = proto.FrameParser()
    got = parser.feed(b"\x00\xff\xaa\x55not-a-record\x11" + raw)
    check("resync past leading garbage", len(got) == 1 and parser.resyncs > 0,
          f"{len(got)} records, {parser.resyncs} resyncs")

    # --- a corrupted payload is rejected, and the next record still arrives
    corrupt = bytearray(raw)
    corrupt[100] ^= 0xFF
    parser = proto.FrameParser()
    got = parser.feed(bytes(corrupt) + raw)
    check("CRC mismatch rejected", parser.crc_errors == 1, f"{parser.crc_errors} crc errors")
    check("good record after a corrupt one", len(got) == 1, f"{len(got)} records")

    # --- a bogus length field is rejected without waiting for data
    bogus = bytearray(raw[:6])
    bogus[4], bogus[5] = 0xFF, 0xFF
    parser = proto.FrameParser()
    got = parser.feed(bytes(bogus) + raw)
    check("bogus length rejected", len(got) == 1, f"{len(got)} records")

    # --- the buffer never grows without bound on pure noise
    parser = proto.FrameParser()
    parser.feed(bytes(rng.integers(0, 256, size=proto.MAX_BUFFER + 5000, dtype=np.uint8)))
    check("noise does not grow the buffer", parser.pending_bytes <= proto.MAX_BUFFER,
          f"{parser.pending_bytes} bytes pending")

    # --- palette
    cmap = mlx_palette.get_cmap("ironbow")
    check("ironbow colormap builds", cmap.name == "ironbow", cmap.name)
    check("every dropdown colormap resolves",
          all(mlx_palette.get_cmap(n) is not None for n in mlx_palette.COLORMAP_NAMES))

    # --- the simulator drives real bytes through the real parser
    q: queue.Queue = queue.Queue(maxsize=64)
    sim = sources.SimulatedSource(q)
    sim.start()
    deadline = time.monotonic() + 4.0
    frames = infos = 0
    while time.monotonic() < deadline and frames < 3:
        try:
            record = q.get(timeout=0.5)
        except queue.Empty:
            continue
        frames += isinstance(record, proto.ThermalFrame)
        infos += isinstance(record, proto.DeviceInfo)
    sim.stop()
    check("simulator produced frames", frames >= 3, f"{frames} frames")
    check("simulator produced INFO", infos >= 1, f"{infos} info records")
    check("simulator parser saw no CRC errors", sim.parser.crc_errors == 0,
          f"{sim.parser.crc_errors}")

    # --- report
    width = max(len(name) for name, _, _ in checks)
    failures = 0
    for name, ok, detail in checks:
        mark = "PASS" if ok else "FAIL"
        if not ok:
            failures += 1
        suffix = f"   {detail}" if detail and not ok else ""
        print(f"[{mark}] {name.ljust(width)}{suffix}")

    print()
    print(f"{len(checks) - failures}/{len(checks)} checks passed")
    return 1 if failures else 0


def smoketest(seconds: float = 12.0) -> int:
    """Drive the real GUI against the simulator and exercise every control.

    This opens a window briefly. It exists because the rendering, statistics,
    probe, ROI and export paths only run inside Tk callbacks — asserting the
    protocol is not the same as knowing the viewer draws.
    """
    args = parse_args(["--simulate"])
    root = tk.Tk()
    viewer = ThermalViewer(root, args)

    failures: list[str] = []
    steps: list[str] = []

    def pump(duration: float) -> None:
        end = time.monotonic() + duration
        while time.monotonic() < end:
            root.update()
            time.sleep(0.01)

    def step(name: str, fn) -> None:
        try:
            fn()
            pump(0.25)
            steps.append(name)
        except Exception as exc:  # noqa: BLE001 - the whole point is to catch these
            failures.append(f"{name}: {type(exc).__name__}: {exc}")

    # wait for the simulator to deliver frames
    deadline = time.monotonic() + seconds
    while viewer.frames_seen < 3 and time.monotonic() < deadline:
        root.update()
        time.sleep(0.01)

    if viewer.frames_seen < 3:
        failures.append(f"only {viewer.frames_seen} frames arrived in {seconds:g}s")

    for name in mlx_palette.COLORMAP_NAMES:
        step(f"colormap {name}", lambda n=name: (viewer.cmap_var.set(n), viewer._redraw()))

    for name in INTERPOLATIONS:
        step(f"interpolation {name}", lambda n=name: (viewer.interp_var.set(n), viewer._redraw()))

    step("bad pixels unfilled", lambda: (viewer.fill_bad_var.set(False), viewer._redraw()))
    step("bad pixels filled", lambda: (viewer.fill_bad_var.set(True), viewer._redraw()))

    step("flip x", lambda: (viewer.flipx_var.set(True), viewer._redraw()))
    step("flip y", lambda: (viewer.flipy_var.set(True), viewer._redraw()))
    step("probe while flipped", lambda: (viewer.probes.append((5, 7)), viewer._redraw()))
    step("unflip", lambda: (viewer.flipx_var.set(False), viewer.flipy_var.set(False), viewer._redraw()))

    step("units F", lambda: (viewer.units_var.set("F"), viewer._on_units_change()))
    step("units C", lambda: (viewer.units_var.set("C"), viewer._on_units_change()))

    step("range robust off", lambda: (viewer.robust_var.set(False), viewer._redraw()))
    step("range robust on", lambda: (viewer.robust_var.set(True), viewer._redraw()))
    step("grab range to manual", viewer._grab_range)
    step("range auto", lambda: (viewer.range_mode_var.set("auto"), viewer._on_range_mode()))

    step("probes", lambda: ([viewer.probes.append(rc) for rc in
                             ((1, 2), (4, 8), (9, 18), (12, 31), (23, 0))],
                            viewer._redraw()))
    step("roi", lambda: (setattr(viewer, "roi", (4, 6, 15, 22)), viewer._redraw()))
    step("cursor readout", lambda: (setattr(viewer, "cursor_rc", (11, 17)), viewer._redraw()))
    step("clear probes", viewer._clear_probes)

    step("freeze", viewer._toggle_freeze)
    step("resume", viewer._toggle_freeze)

    step("snapshot", viewer._snapshot)

    def record_round_trip() -> None:
        CAPTURE_DIR.mkdir(parents=True, exist_ok=True)
        path = CAPTURE_DIR / "smoketest_stream.csv"
        viewer.recorder = CsvRecorder(path, proto.ROWS, proto.COLS)
        viewer.record_btn.configure(text="Stop recording")
        pump(1.5)
        frames = viewer.recorder.frames
        viewer._toggle_record()
        if frames < 1:
            raise AssertionError("recorder captured no frames")
        line_count = sum(1 for _ in path.open(encoding="utf-8"))
        if line_count != frames + 1:
            raise AssertionError(f"csv has {line_count} lines for {frames} frames + header")

    step("record csv", record_round_trip)

    step("board apply", viewer._apply_board)
    step("stream toggle", lambda: viewer._send("s"))
    step("stream toggle back", lambda: viewer._send("s"))
    step("bad command warns", lambda: viewer._send("z"))
    step("refresh ports", viewer.refresh_ports)

    pump(1.0)
    final_frames = viewer.frames_seen
    step("close", viewer.on_close)

    print(f"frames received: {final_frames}")
    print(f"steps exercised: {len(steps)}")
    for failure in failures:
        print(f"[FAIL] {failure}")

    if failures:
        print(f"\n{len(failures)} smoketest failure(s)")
        return 1

    print("\nGUI smoketest passed")
    return 0


# ==========================================================================
# entry point
# ==========================================================================
def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=APP_TITLE)
    p.add_argument("--port", help="serial port to open at startup, e.g. COM7")
    p.add_argument("--baud", default=115200, type=int,
                   help="nominal baud rate (ignored by native USB CDC)")
    p.add_argument("--simulate", action="store_true", help="run the synthetic source, no hardware")
    p.add_argument("--glitch", action="store_true",
                   help="with --simulate, inject line noise to exercise the resync counters")
    p.add_argument("--replay", help="replay a raw byte dump captured with --record-raw")
    p.add_argument("--replay-fps", default=4.0, type=float, help="replay pacing")
    p.add_argument("--loop", action="store_true", help="loop the replay file")
    p.add_argument("--record-raw", help="tee every received byte to this file")
    p.add_argument("--units", default="C", choices=("C", "F"), help="initial temperature units")
    p.add_argument("--cmap", default="ironbow", choices=mlx_palette.COLORMAP_NAMES)
    p.add_argument("--size", default="medium", choices=tuple(FIGURE_SIZES),
                   help="thermal image panel size")
    p.add_argument("--flip-x", action="store_true", help="mirror the image horizontally")
    p.add_argument("--flip-y", action="store_true", help="mirror the image vertically")
    p.add_argument("--list-ports", action="store_true", help="print the serial ports and exit")
    p.add_argument("--selftest", action="store_true", help="run headless protocol checks and exit")
    p.add_argument("--smoketest", action="store_true",
                   help="drive the real GUI against the simulator, exercise every control, exit")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)

    if args.selftest:
        return selftest()

    if args.smoketest:
        return smoketest()

    if args.list_ports:
        for choice in sources.list_ports():
            print(choice.label)
        return 0

    root = tk.Tk()
    ThermalViewer(root, args)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
