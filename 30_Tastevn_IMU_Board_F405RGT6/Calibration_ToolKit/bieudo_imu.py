import tkinter as tk
from tkinter import ttk
import matplotlib
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
import time
import serial
import serial.tools.list_ports

matplotlib.use("TkAgg")

# --- Data buffer ---
time_buf = deque()
ch1_buf = deque()
ch2_buf = deque()
ch3_buf = deque()

# --- Tkinter root ---
root = tk.Tk()
root.title("IMU Monitor")
root.geometry("1300x750")

# --- Layout ---
left_frame = tk.Frame(root)
left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

right_frame = tk.Frame(root, bg="#f0f0f0", width=400)
right_frame.pack(side=tk.RIGHT, fill=tk.Y)

# --- Matplotlib figure ---
fig, ax = plt.subplots(figsize=(7,5))
line1, = ax.plot([], [], label="Channel 1")
line2, = ax.plot([], [], label="Channel 2")
line3, = ax.plot([], [], label="Channel 3")

ax.set_ylim(-190, 190)
ax.set_xlim(0, 5)
ax.set_xlabel("Time (s)")
ax.set_ylabel("Value")
ax.legend()
ax.grid(True)

canvas = FigureCanvasTkAgg(fig, master=left_frame)
canvas.draw()
canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

# --- Title ---
title = tk.Label(right_frame, text="IMU Settings & Monitor", bg="#f0f0f0", font=("Arial", 14, "bold"))
title.pack(pady=10)

# --- IMU Data ---
frm_data = tk.LabelFrame(right_frame, text="IMU Data", bg="#f0f0f0")
frm_data.pack(fill="x", padx=10, pady=5)

def add_entry(frame, text, row, col):
    tk.Label(frame, text=text, bg="#f0f0f0").grid(row=row, column=col*2, padx=5, pady=5, sticky="w")
    e = ttk.Entry(frame, width=8)
    e.grid(row=row, column=col*2+1, padx=5, pady=5, sticky="w")
    return e

# Cột 1: Accel
entry_ax = add_entry(frm_data, "ax:", 0, 0)
entry_ay = add_entry(frm_data, "ay:", 1, 0)
entry_az = add_entry(frm_data, "az:", 2, 0)

# Cột 2: Gyro
entry_gx = add_entry(frm_data, "gx:", 0, 1)
entry_gy = add_entry(frm_data, "gy:", 1, 1)
entry_gz = add_entry(frm_data, "gz:", 2, 1)

# Cột 3: Euler
entry_roll  = add_entry(frm_data, "Roll:", 0, 2)
entry_pitch = add_entry(frm_data, "Pitch:", 1, 2)
entry_yaw   = add_entry(frm_data, "Yaw:", 2, 2)

# --- Plot Settings ---
frm_plot = tk.LabelFrame(right_frame, text="Plot Settings", bg="#f0f0f0")
frm_plot.pack(fill="x", padx=10, pady=10)

tk.Label(frm_plot, text="Time Window (s):", bg="#f0f0f0").grid(row=0, column=0, padx=5, pady=5, sticky="w")
entry_twindow = ttk.Entry(frm_plot, width=10)
entry_twindow.insert(0, "5")
entry_twindow.grid(row=0, column=1, padx=5, pady=5, sticky="w")

tk.Label(frm_plot, text="Y Min:", bg="#f0f0f0").grid(row=1, column=0, padx=5, pady=5, sticky="w")
entry_ymin = ttk.Entry(frm_plot, width=10)
entry_ymin.insert(0, "-180")
entry_ymin.grid(row=1, column=1, padx=5, pady=5, sticky="w")

tk.Label(frm_plot, text="Y Max:", bg="#f0f0f0").grid(row=2, column=0, padx=5, pady=5, sticky="w")
entry_ymax = ttk.Entry(frm_plot, width=10)
entry_ymax.insert(0, "180")
entry_ymax.grid(row=2, column=1, padx=5, pady=5, sticky="w")

# --- Serial Settings ---
frm_serial = tk.LabelFrame(right_frame, text="Serial Settings", bg="#f0f0f0")
frm_serial.pack(fill="x", padx=10, pady=10)

tk.Label(frm_serial, text="Port:", bg="#f0f0f0").grid(row=0, column=0, padx=5, pady=5)
combo_port = ttk.Combobox(frm_serial, width=12)
combo_port.grid(row=0, column=1, padx=5, pady=5)

tk.Label(frm_serial, text="Baud:", bg="#f0f0f0").grid(row=0, column=2, padx=5, pady=5)
combo_baud = ttk.Combobox(frm_serial, values=["9600","57600","115200","230400"], width=8)
combo_baud.grid(row=0, column=3, padx=5, pady=5)
combo_baud.set("115200")

btn_connect = ttk.Button(frm_serial, text="Connect")
btn_connect.grid(row=0, column=4, padx=5, pady=5)

# --- Auto refresh COM ports ---
def refresh_ports():
    current = combo_port.get()
    ports = [p.device for p in serial.tools.list_ports.comports()]
    combo_port["values"] = ports
    if current in ports:
        combo_port.set(current)
    elif ports:
        combo_port.current(0)
    root.after(1000, refresh_ports)

refresh_ports()

# --- IMU Selection (3x3 buttons) ---
frm_matrix = tk.LabelFrame(right_frame, text="Select IMU", bg="#f0f0f0")
frm_matrix.pack(fill="x", padx=10, pady=10)

selected_imu = tk.IntVar(value=-1)
btn_matrix = []

def select_imu(i):
    selected_imu.set(i)
    for r in range(3):
        for c in range(3):
            idx = r*3 + c
            if idx == i:
                btn_matrix[r][c].config(bg="lightblue", relief="sunken")
            else:
                btn_matrix[r][c].config(bg="SystemButtonFace", relief="raised")

    # Gửi ký tự A..I
    if is_connected and ser:
        try:
            char_to_send = chr(ord('A') + i)
            ser.write(char_to_send.encode())
            print(f"Sent: {char_to_send}")
        except Exception as e:
            print("Serial send error:", e)

for r in range(3):
    row = []
    for c in range(3):
        idx = r*3 + c
        b = tk.Button(frm_matrix, text=f"IMU {idx}", height=2, width=8,
                      command=lambda i=idx: select_imu(i))
        b.grid(row=r, column=c, padx=5, pady=5, sticky="nsew")
        row.append(b)
    btn_matrix.append(row)
for c in range(3):
    frm_matrix.columnconfigure(c, weight=1)

# --- Serial connection ---
ser = None
is_connected = False
def toggle_connection():
    global ser, is_connected
    if not is_connected:
        try:
            port = combo_port.get()
            baud = int(combo_baud.get())
            ser = serial.Serial(port, baud, timeout=0.05)
            btn_connect.config(text="Disconnect")
            is_connected = True
            print(f"Connected {port} @ {baud}")
        except Exception as e:
            print("Serial error:", e)
    else:
        if ser and ser.is_open:
            ser.close()
        btn_connect.config(text="Connect")
        is_connected = False
        print("Disconnected")

btn_connect.config(command=toggle_connection)

# --- Update function ---
start_time = time.time()
def update(frame):
    now = time.time() - start_time
    ch1 = ch2 = ch3 = 0
    label1 = label2 = label3 = ""

    if is_connected and ser:
        try:
            line = None
            while ser.in_waiting:
                raw = ser.readline()
                if raw:
                    line = raw.decode(errors="ignore").strip()

            if line:
                # Euler mode
                if line.startswith("R") and "P" in line and "Y" in line:
                    parts = [p.strip() for p in line.split(",")]
                    if len(parts) >= 3:
                        roll = float(parts[0][1:])
                        pitch = float(parts[1][1:])
                        yaw = float(parts[2][1:])
                        ch1, ch2, ch3 = roll, pitch, yaw
                        label1, label2, label3 = "Roll", "Pitch", "Yaw"

                        entry_roll.delete(0, tk.END);  entry_roll.insert(0, f"{roll:.2f}")
                        entry_pitch.delete(0, tk.END); entry_pitch.insert(0, f"{pitch:.2f}")
                        entry_yaw.delete(0, tk.END);   entry_yaw.insert(0, f"{yaw:.2f}")

                        entry_ymin.delete(0, tk.END); entry_ymin.insert(0, "-180")
                        entry_ymax.delete(0, tk.END); entry_ymax.insert(0, "180")

                # Raw mode
                else:
                    values = [v.strip() for v in line.split(",")]
                    if len(values) >= 6:
                        ax_val = float(values[0])
                        ay_val = float(values[1])
                        az_val = float(values[2])
                        gx_val = float(values[3])
                        gy_val = float(values[4])
                        gz_val = float(values[5])

                        for entry, val in zip(
                            [entry_ax, entry_ay, entry_az, entry_gx, entry_gy, entry_gz],
                            [ax_val, ay_val, az_val, gx_val, gy_val, gz_val]
                        ):
                            entry.delete(0, tk.END)
                            entry.insert(0, f"{val:.2f}")

                        ch1, ch2, ch3 = gx_val, gy_val, gz_val
                        label1, label2, label3 = "gx", "gy", "gz"

                        entry_ymin.delete(0, tk.END); entry_ymin.insert(0, "-5000")
                        entry_ymax.delete(0, tk.END); entry_ymax.insert(0, "5000")

        except Exception as e:
            print("Parse error:", e)

    # --- Update plot ---
    time_buf.append(now)
    ch1_buf.append(ch1)
    ch2_buf.append(ch2)
    ch3_buf.append(ch3)

    try:
        twindow = float(entry_twindow.get())
    except:
        twindow = 5.0

    while time_buf and (now - time_buf[0]) > twindow:
        time_buf.popleft(); ch1_buf.popleft(); ch2_buf.popleft(); ch3_buf.popleft()

    line1.set_data(time_buf, ch1_buf)
    line2.set_data(time_buf, ch2_buf)
    line3.set_data(time_buf, ch3_buf)
    ax.set_xlim(max(0, now - twindow), now)

    try:
        ymin = float(entry_ymin.get()); ymax = float(entry_ymax.get())
        ax.set_ylim(ymin, ymax)
    except: pass

    return line1, line2, line3

ani = FuncAnimation(fig, update, interval=10, blit=False)

root.mainloop()
