import time
import threading
import queue
from collections import deque
import tkinter as tk
from tkinter import ttk, messagebox

import serial
import serial.tools.list_ports

import numpy as np
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D

IMU_COUNT = 9

# ===== PERF TUNING =====
MAX_QUEUE = 4000
UI_TICK_MS = 5

DRAW_FPS_SINGLE = 60
DRAW_FPS_COMPARE = 60          # giờ compare cũng 60Hz được vì chỉ còn 6 artist

MAX_PLOT_POINTS_SINGLE = 1400
MAX_PLOT_POINTS_COMPARE = 700  # đủ mượt, nếu máy yếu giảm 400-500

MAX_SAMPLES = 8000             # ring buffer theo số mẫu (khỏi prune loop)


def list_serial_ports():
    return [p.device for p in serial.tools.list_ports.comports()]


def parse_imu9_line(line: str):
    s = line.strip()
    if not s.startswith("IMU9,"):
        return None

    payload = s[5:]
    dev_chunks = payload.split(";")
    out = {}

    for chunk in dev_chunks:
        if not chunk:
            continue
        fields = chunk.split(",")
        if len(fields) != 7:
            return None
        try:
            dev = int(fields[0])
            vals = [int(x) for x in fields[1:]]
        except ValueError:
            return None

        if not (0 <= dev < IMU_COUNT):
            return None

        acc = vals[0:3]
        gyro = vals[3:6]
        out[dev] = (acc, gyro)

    if len(out) != IMU_COUNT:
        return None
    return out


class IMU9PlotterApp:
    def __init__(self, root):
        self.root = root
        self.root.title("IMU9 UART Plotter (compare uses LineCollection, right-edge fixed)")

        # ---- serial ----
        self.ser = None
        self.running = False
        self.reader_thread = None
        self.q = queue.Queue(maxsize=MAX_QUEUE)

        self.drop_frames = 0
        self.invalid_lines = 0
        self.last_draw_time = 0.0

        # ---- UI vars ----
        self.port_var = tk.StringVar()
        self.baud_var = tk.IntVar(value=921600)

        self.mode_var = tk.StringVar(value="compare")  # compare | single
        self.dev_var = tk.IntVar(value=0)
        self.window_sec_var = tk.DoubleVar(value=10.0)

        self.acc_ymin_var = tk.StringVar(value="-20000")
        self.acc_ymax_var = tk.StringVar(value="20000")
        self.gyr_ymin_var = tk.StringVar(value="-20000")
        self.gyr_ymax_var = tk.StringVar(value="20000")

        self.status_var = tk.StringVar(value="Disconnected")

        # ---- ring buffers ----
        self.tbuf = deque(maxlen=MAX_SAMPLES)
        self.buf = [[deque(maxlen=MAX_SAMPLES) for _ in range(IMU_COUNT)] for _ in range(6)]  # 6 dims

        # ---- plot state ----
        self.fig = None
        self.canvas = None
        self.axes = []
        self.lines = []                 # single mode lines
        self.collections = []           # compare mode collections (6 collections)
        self.compare_colors = []        # dev colors
        self._bgs = None
        self._need_recache = True
        self._last_w = None

        # ---- UI + plot ----
        self._build_ui()
        self._build_plot()

        self.root.after(UI_TICK_MS, self._tick)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ---------------- UI ----------------
    def _build_ui(self):
        top = ttk.Frame(self.root, padding=8)
        top.pack(side=tk.TOP, fill=tk.X)

        ttk.Label(top, text="Port").grid(row=0, column=0, sticky="w")
        self.port_cb = ttk.Combobox(top, textvariable=self.port_var, width=18, values=list_serial_ports())
        self.port_cb.grid(row=0, column=1, padx=6)

        ttk.Button(top, text="Refresh", command=self._refresh_ports).grid(row=0, column=2, padx=6)

        ttk.Label(top, text="Baud").grid(row=0, column=3, sticky="w")
        ttk.Entry(top, textvariable=self.baud_var, width=10).grid(row=0, column=4, padx=6)

        ttk.Button(top, text="Connect", command=self.connect).grid(row=0, column=5, padx=6)
        ttk.Button(top, text="Disconnect", command=self.disconnect).grid(row=0, column=6, padx=6)

        ttk.Label(top, textvariable=self.status_var).grid(row=0, column=7, padx=10, sticky="e")

        ttk.Separator(top, orient="horizontal").grid(row=1, column=0, columnspan=8, sticky="ew", pady=8)

        ttk.Label(top, text="Mode").grid(row=2, column=0, sticky="w")
        ttk.Radiobutton(top, text="Compare 9 dev (6 plots)", variable=self.mode_var, value="compare",
                        command=self._build_plot).grid(row=2, column=1, sticky="w")
        ttk.Radiobutton(top, text="Single dev (2 plots)", variable=self.mode_var, value="single",
                        command=self._build_plot).grid(row=2, column=2, sticky="w")

        ttk.Label(top, text="Dev").grid(row=2, column=3, sticky="w")
        ttk.Combobox(top, textvariable=self.dev_var, width=6,
                     values=list(range(IMU_COUNT)), state="readonly").grid(row=2, column=4, padx=6, sticky="w")

        ttk.Label(top, text="Window (s)").grid(row=2, column=5, sticky="e")
        ttk.Entry(top, textvariable=self.window_sec_var, width=8).grid(row=2, column=6, padx=6, sticky="w")

        yfrm = ttk.Frame(self.root, padding=(8, 0, 8, 6))
        yfrm.pack(side=tk.TOP, fill=tk.X)

        ttk.Label(yfrm, text="ACC Ymin").grid(row=0, column=0, sticky="w")
        ttk.Entry(yfrm, textvariable=self.acc_ymin_var, width=10).grid(row=0, column=1, padx=6)
        ttk.Label(yfrm, text="ACC Ymax").grid(row=0, column=2, sticky="w")
        ttk.Entry(yfrm, textvariable=self.acc_ymax_var, width=10).grid(row=0, column=3, padx=6)

        ttk.Label(yfrm, text="GYRO Ymin").grid(row=0, column=4, sticky="w")
        ttk.Entry(yfrm, textvariable=self.gyr_ymin_var, width=10).grid(row=0, column=5, padx=6)
        ttk.Label(yfrm, text="GYRO Ymax").grid(row=0, column=6, sticky="w")
        ttk.Entry(yfrm, textvariable=self.gyr_ymax_var, width=10).grid(row=0, column=7, padx=6)

        ttk.Button(yfrm, text="Apply Y", command=self._apply_y_limits).grid(row=0, column=8, padx=10)

    def _refresh_ports(self):
        ports = list_serial_ports()
        self.port_cb["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    # ---------------- Serial ----------------
    def connect(self):
        if self.ser:
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("Error", "Chọn COM port trước")
            return
        try:
            self.ser = serial.Serial(port, int(self.baud_var.get()), timeout=0.01, write_timeout=0)
            self.ser.reset_input_buffer()
        except Exception as e:
            messagebox.showerror("Error", f"Không mở được port: {e}")
            self.ser = None
            return

        self.drop_frames = 0
        self.invalid_lines = 0
        self.last_draw_time = 0.0
        self._clear_buffers()

        self.running = True
        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader_thread.start()
        self.status_var.set("Connected")

    def disconnect(self):
        self.running = False
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.status_var.set("Disconnected")

    def _reader_loop(self):
        while self.running and self.ser:
            try:
                line = self.ser.readline()
                if not line:
                    continue
                line = line.decode("utf-8", errors="ignore")
            except Exception:
                continue

            parsed = parse_imu9_line(line)
            if parsed is None:
                self.invalid_lines += 1
                continue

            t = time.perf_counter()

            try:
                self.q.put_nowait((t, parsed))
            except queue.Full:
                try:
                    _ = self.q.get_nowait()
                except queue.Empty:
                    pass
                try:
                    self.q.put_nowait((t, parsed))
                    self.drop_frames += 1
                except queue.Full:
                    pass

    # ---------------- Plot ----------------
    def _on_canvas_resize(self, _evt=None):
        self._need_recache = True

    def _build_plot(self):
        if self.canvas:
            self.canvas.get_tk_widget().destroy()

        self.fig = Figure(figsize=(10, 6), dpi=100)
        self.axes = []
        self.lines = []
        self.collections = []
        self._bgs = None
        self._need_recache = True
        self._last_w = None

        mode = self.mode_var.get()

        if mode == "compare":
            titles = ["Ax", "Ay", "Az", "Gx", "Gy", "Gz"]

            # lấy màu dev theo prop_cycle của matplotlib
            tmp_ax = self.fig.add_subplot(111)
            self.compare_colors = [tmp_ax._get_lines.get_next_color() for _ in range(IMU_COUNT)]
            tmp_ax.remove()

            for idx in range(6):
                ax = self.fig.add_subplot(3, 2, idx + 1)
                ax.set_title(titles[idx])
                ax.set_xlabel("time (s)")
                ax.set_ylabel("raw")
                ax.axvline(0.0, linewidth=1)  # mép phải
                self.axes.append(ax)

                # 1 collection chứa 9 đường
                lc = LineCollection([], colors=self.compare_colors, linewidths=1)
                ax.add_collection(lc)
                self.collections.append(lc)

            # legend dev0..dev8 (dùng handle giả)
            handles = [Line2D([0], [0], color=self.compare_colors[i], lw=2) for i in range(IMU_COUNT)]
            self.axes[0].legend(handles, [f"dev{i}" for i in range(IMU_COUNT)],
                                loc="upper right", fontsize=8, ncol=3)

        else:
            ax1 = self.fig.add_subplot(2, 1, 1)
            ax2 = self.fig.add_subplot(2, 1, 2)
            ax1.set_xlabel("time (s)"); ax2.set_xlabel("time (s)")
            ax1.set_ylabel("raw");     ax2.set_ylabel("raw")
            ax1.axvline(0.0, linewidth=1)
            ax2.axvline(0.0, linewidth=1)
            self.axes = [ax1, ax2]

            acc_lines = [ax1.plot([], [], linewidth=1)[0] for _ in range(3)]
            gyr_lines = [ax2.plot([], [], linewidth=1)[0] for _ in range(3)]
            ax1.legend(["x", "y", "z"], loc="upper right", fontsize=9)
            ax2.legend(["x", "y", "z"], loc="upper right", fontsize=9)
            self.lines = [acc_lines, gyr_lines]

        self.fig.tight_layout()
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.root)
        self.canvas.draw()
        w = self.canvas.get_tk_widget()
        w.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        w.bind("<Configure>", self._on_canvas_resize)

        self._apply_y_limits()
        self._need_recache = True

    def _get_float_or_none(self, s):
        s = (s or "").strip()
        if s == "":
            return None
        try:
            return float(s)
        except ValueError:
            return None

    def _apply_y_limits(self):
        acc_ymin = self._get_float_or_none(self.acc_ymin_var.get())
        acc_ymax = self._get_float_or_none(self.acc_ymax_var.get())
        gyr_ymin = self._get_float_or_none(self.gyr_ymin_var.get())
        gyr_ymax = self._get_float_or_none(self.gyr_ymax_var.get())

        if self.mode_var.get() == "compare":
            for i in range(3):
                if acc_ymin is not None and acc_ymax is not None and acc_ymin < acc_ymax:
                    self.axes[i].set_ylim(acc_ymin, acc_ymax)
            for i in range(3, 6):
                if gyr_ymin is not None and gyr_ymax is not None and gyr_ymin < gyr_ymax:
                    self.axes[i].set_ylim(gyr_ymin, gyr_ymax)
        else:
            if len(self.axes) == 2:
                if acc_ymin is not None and acc_ymax is not None and acc_ymin < acc_ymax:
                    self.axes[0].set_ylim(acc_ymin, acc_ymax)
                if gyr_ymin is not None and gyr_ymax is not None and gyr_ymin < gyr_ymax:
                    self.axes[1].set_ylim(gyr_ymin, gyr_ymax)

        self._need_recache = True

    def _clear_buffers(self):
        self.tbuf.clear()
        for d in range(6):
            for dev in range(IMU_COUNT):
                self.buf[d][dev].clear()

    def _append_frame(self, t, parsed):
        self.tbuf.append(t)
        for dev in range(IMU_COUNT):
            acc, gyro = parsed[dev]
            vals = [acc[0], acc[1], acc[2], gyro[0], gyro[1], gyro[2]]
            for d in range(6):
                self.buf[d][dev].append(vals[d])

    def _ds_indices_keep_last(self, n, max_points):
        if n <= max_points:
            return list(range(n))
        step = max(1, n // max_points)
        idx = list(range(0, n, step))
        if idx[-1] != n - 1:
            idx.append(n - 1)
        return idx

    def _recache_backgrounds(self):
        w = float(self.window_sec_var.get())
        for ax in self.axes:
            ax.set_xlim(-w, 0.0)

        self.canvas.draw()
        self._bgs = [self.canvas.copy_from_bbox(ax.bbox) for ax in self.axes]
        self._need_recache = False
        self._last_w = w

    def _target_fps(self):
        return DRAW_FPS_COMPARE if self.mode_var.get() == "compare" else DRAW_FPS_SINGLE

    # ---------------- main loop ----------------
    def _tick(self):
        now = time.perf_counter()
        updated = False

        while True:
            try:
                t, parsed = self.q.get_nowait()
            except queue.Empty:
                break
            self._append_frame(t, parsed)
            updated = True

        if self.tbuf:
            lag_ms = (now - self.tbuf[-1]) * 1000.0
        else:
            lag_ms = 0.0
        self.status_var.set(
            f"Lag {lag_ms:.0f}ms | Q {self.q.qsize()} | Drop {self.drop_frames} | Bad {self.invalid_lines}"
        )

        fps = self._target_fps()
        if (now - self.last_draw_time) >= (1.0 / fps):
            self._refresh_plot()
            self.last_draw_time = now

        self.root.after(UI_TICK_MS, self._tick)

    def _refresh_plot(self):
        if not self.canvas or not self.axes:
            return

        w = float(self.window_sec_var.get())
        if self._last_w is None or abs(w - self._last_w) > 1e-9:
            self._need_recache = True
        if self._need_recache or self._bgs is None:
            self._recache_backgrounds()

        if not self.tbuf:
            for i, ax in enumerate(self.axes):
                self.canvas.restore_region(self._bgs[i])
                self.canvas.blit(ax.bbox)
            self.canvas.flush_events()
            return

        # NEO MÉP PHẢI: newest = 0
        t_latest = self.tbuf[-1]
        t_list = list(self.tbuf)
        x_full = np.array([ti - t_latest for ti in t_list], dtype=np.float32)
        x_full[-1] = 0.0

        mode = self.mode_var.get()

        if mode == "compare":
            # downsample 1 lần cho x (dùng chung mọi dev)
            idx = self._ds_indices_keep_last(len(x_full), MAX_PLOT_POINTS_COMPARE)
            x = x_full[idx]

            for d in range(6):
                ax = self.axes[d]
                self.canvas.restore_region(self._bgs[d])

                # build 9 segments cho 1 collection
                segs = []
                for dev in range(IMU_COUNT):
                    y_full = list(self.buf[d][dev])
                    if len(y_full) < len(x_full):
                        # safety nếu lệch (hiếm)
                        n = min(len(y_full), len(x_full))
                        idx2 = self._ds_indices_keep_last(n, MAX_PLOT_POINTS_COMPARE)
                        x2 = x_full[:n][idx2]
                        y2 = np.array([y_full[i] for i in idx2], dtype=np.float32)
                        segs.append(np.column_stack((x2, y2)))
                    else:
                        y = np.array([y_full[i] for i in idx], dtype=np.float32)
                        segs.append(np.column_stack((x, y)))

                self.collections[d].set_segments(segs)
                ax.draw_artist(self.collections[d])

                self.canvas.blit(ax.bbox)

        else:
            dev = int(self.dev_var.get())
            idx = self._ds_indices_keep_last(len(x_full), MAX_PLOT_POINTS_SINGLE)
            x = x_full[idx]

            # ACC
            ax1, ax2 = self.axes
            self.canvas.restore_region(self._bgs[0])
            for i in range(3):
                y_full = list(self.buf[i][dev])
                y = np.array([y_full[k] for k in idx], dtype=np.float32) if len(y_full) >= len(x_full) else np.array([], dtype=np.float32)
                self.lines[0][i].set_data(x, y)
                ax1.draw_artist(self.lines[0][i])
            self.canvas.blit(ax1.bbox)

            # GYRO
            self.canvas.restore_region(self._bgs[1])
            for i in range(3):
                y_full = list(self.buf[3 + i][dev])
                y = np.array([y_full[k] for k in idx], dtype=np.float32) if len(y_full) >= len(x_full) else np.array([], dtype=np.float32)
                self.lines[1][i].set_data(x, y)
                ax2.draw_artist(self.lines[1][i])
            self.canvas.blit(ax2.bbox)

        self.canvas.flush_events()

    def on_close(self):
        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = IMU9PlotterApp(root)
    app._refresh_ports()
    root.mainloop()
