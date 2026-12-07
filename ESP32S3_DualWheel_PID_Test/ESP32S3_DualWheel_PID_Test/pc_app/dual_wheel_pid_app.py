import tkinter as tk
from tkinter import ttk, messagebox
import threading
import queue
import time

import serial
from serial.tools import list_ports


BAUD = 115200


class WheelPanel(ttk.LabelFrame):
    def __init__(self, master, title, defaults):
        super().__init__(master, text=title, padding=10)

        self.vars = {
            "rpm": tk.StringVar(value=str(defaults["rpm"])),
            "kp": tk.StringVar(value=str(defaults["kp"])),
            "ki": tk.StringVar(value=str(defaults["ki"])),
            "kd": tk.StringVar(value=str(defaults["kd"])),
            "cpr": tk.StringVar(value=str(defaults["cpr"])),
        }

        labels = [
            ("Target RPM", "rpm"),
            ("Kp", "kp"),
            ("Ki", "ki"),
            ("Kd", "kd"),
            ("CPR", "cpr"),
        ]

        for row, (label, key) in enumerate(labels):
            ttk.Label(self, text=label).grid(row=row, column=0, sticky="w", padx=(0, 8), pady=3)
            ttk.Entry(self, textvariable=self.vars[key], width=12).grid(row=row, column=1, sticky="ew", pady=3)

        ttk.Separator(self).grid(row=5, column=0, columnspan=2, sticky="ew", pady=8)

        self.actual_var = tk.StringVar(value="0.00")
        self.pwm_var = tk.StringVar(value="0.0")
        self.err_var = tk.StringVar(value="0.00")
        self.count_var = tk.StringVar(value="0")

        stats = [
            ("RPM thực", self.actual_var),
            ("PWM", self.pwm_var),
            ("Error", self.err_var),
            ("Count", self.count_var),
        ]

        for i, (label, var) in enumerate(stats, start=6):
            ttk.Label(self, text=label).grid(row=i, column=0, sticky="w", pady=2)
            ttk.Label(self, textvariable=var, font=("Segoe UI", 10, "bold")).grid(
                row=i, column=1, sticky="e", pady=2
            )

        self.columnconfigure(1, weight=1)

    def get_values(self):
        try:
            return {
                "rpm": float(self.vars["rpm"].get()),
                "kp": float(self.vars["kp"].get()),
                "ki": float(self.vars["ki"].get()),
                "kd": float(self.vars["kd"].get()),
                "cpr": float(self.vars["cpr"].get()),
            }
        except ValueError:
            raise ValueError("Thông số PID/RPM/CPR phải là số.")

    def update_live(self, actual, pwm, err, count):
        self.actual_var.set(f"{actual:.2f}")
        self.pwm_var.set(f"{pwm:.1f}")
        self.err_var.set(f"{err:.2f}")
        self.count_var.set(str(count))


class DualPIDApp:
    def __init__(self, root):
        self.root = root
        self.root.title("ESP32-S3 Dual Wheel PID Tester")
        self.root.geometry("900x620")
        self.root.minsize(820, 560)

        self.ser = None
        self.rx_thread = None
        self.rx_queue = queue.Queue()
        self.running = True
        self.firmware_seen = False
        self.cfg_seen = False
        self.telemetry_seen = False

        self.port_var = tk.StringVar()
        self.status_var = tk.StringVar(value="Chưa kết nối")
        self.select_var = tk.StringVar(value="B")

        self.build_ui()
        self.refresh_ports()

        self.root.after(50, self.process_rx_queue)
        self.root.after(300, self.heartbeat)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def build_ui(self):
        top = ttk.Frame(self.root, padding=10)
        top.pack(fill="x")

        ttk.Label(top, text="COM Port").pack(side="left")
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=18, state="readonly")
        self.port_combo.pack(side="left", padx=6)

        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left")
        ttk.Button(top, text="Kết nối", command=self.connect).pack(side="left", padx=(8, 2))
        ttk.Button(top, text="Ngắt", command=self.disconnect).pack(side="left", padx=2)
        ttk.Button(top, text="GET CFG", command=lambda: self.send_safe("GET")).pack(side="left", padx=2)
        ttk.Button(top, text="PING", command=lambda: self.send_safe("PING")).pack(side="left", padx=2)

        ttk.Label(top, textvariable=self.status_var).pack(side="right")

        body = ttk.Frame(self.root, padding=(10, 0, 10, 10))
        body.pack(fill="both", expand=True)

        defaults = dict(rpm=30, kp=2.2, ki=4.0, kd=0.0, cpr=1967.10)
        self.left_panel = WheelPanel(body, "Bánh trái", defaults)
        self.right_panel = WheelPanel(body, "Bánh phải", defaults)

        self.left_panel.grid(row=0, column=0, padx=(0, 5), sticky="nsew")
        self.right_panel.grid(row=0, column=1, padx=(5, 0), sticky="nsew")

        body.columnconfigure(0, weight=1)
        body.columnconfigure(1, weight=1)

        ctrl = ttk.LabelFrame(body, text="Điều khiển", padding=10)
        ctrl.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(10, 0))

        ttk.Label(ctrl, text="Chọn bánh:").grid(row=0, column=0, padx=(0, 8))

        for col, (text, value) in enumerate(
            [("Trái", "L"), ("Phải", "R"), ("Cả hai", "B")], start=1
        ):
            ttk.Radiobutton(ctrl, text=text, variable=self.select_var, value=value).grid(
                row=0, column=col, padx=6
            )

        ttk.Button(ctrl, text="ÁP DỤNG THÔNG SỐ", command=self.apply_params).grid(
            row=0, column=4, padx=(20, 6)
        )

        ttk.Button(ctrl, text="CHẠY", command=self.start_selected).grid(
            row=0, column=5, padx=6
        )

        ttk.Button(ctrl, text="DỪNG", command=self.stop_selected).grid(
            row=0, column=6, padx=6
        )

        ttk.Button(ctrl, text="RESET ENCODER", command=self.zero_selected).grid(
            row=0, column=7, padx=6
        )

        note = ttk.Label(
            body,
            text=(
                "RPM dương = chiều tiến theo cấu hình firmware; RPM âm = chạy ngược. "
                "Lần test đầu hãy nhấc cả hai bánh khỏi mặt đất."
            ),
            foreground="#8a3b00"
        )
        note.grid(row=2, column=0, columnspan=2, sticky="w", pady=(8, 4))

        log_frame = ttk.LabelFrame(body, text="Log", padding=6)
        log_frame.grid(row=3, column=0, columnspan=2, sticky="nsew")
        body.rowconfigure(3, weight=1)

        self.log = tk.Text(log_frame, height=10, wrap="none")
        self.log.pack(fill="both", expand=True)

    def refresh_ports(self):
        ports = [p.device for p in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def connect(self):
        if self.ser and self.ser.is_open:
            return

        port = self.port_var.get()
        if not port:
            messagebox.showwarning("COM", "Không tìm thấy COM port.")
            return

        try:
            self.ser = serial.Serial(port, BAUD, timeout=0.2)
            # Opening USB serial may reset ESP32. Never discard READY/CFG/TEL.
            self.firmware_seen = False
            self.cfg_seen = False
            self.telemetry_seen = False
            self.status_var.set(f"Mở {port} @ {BAUD}; chờ ESP32 phản hồi")
            self.write_log(f"[APP] Port opened: {port}; waiting for firmware")

            self.rx_thread = threading.Thread(target=self.reader_loop, daemon=True)
            self.rx_thread.start()

            # Re-send GET after setup() has time to finish on an ESP32 reset.
            self.root.after(700, self.request_config)
            self.root.after(1900, self.request_config_if_missing)
        except Exception as e:
            self.ser = None
            messagebox.showerror("Kết nối thất bại", str(e))

    def request_config(self):
        if self.ser and self.ser.is_open:
            self.send_safe("GET")

    def request_config_if_missing(self):
        if self.ser and self.ser.is_open and not self.cfg_seen:
            self.write_log("[APP] No CFG yet; retrying GET")
            self.send_safe("GET")

    def disconnect(self):
        try:
            if self.ser and self.ser.is_open:
                self.send("STOP,B")
                time.sleep(0.05)
                self.ser.close()
        except Exception:
            pass

        self.ser = None
        self.firmware_seen = False
        self.cfg_seen = False
        self.telemetry_seen = False
        self.status_var.set("Chưa kết nối")
        self.write_log("[APP] Disconnected")

    def send(self, command):
        if not self.ser or not self.ser.is_open:
            raise RuntimeError("Chưa kết nối ESP32.")

        self.ser.write((command + "\n").encode("utf-8"))
        self.ser.flush()
        if command != "PING":
            self.write_log("[TX] " + command)

    def send_safe(self, command):
        try:
            self.send(command)
            return True
        except Exception as e:
            messagebox.showerror("Serial", str(e))
            return False

    def build_set_command(self, side):
        panel = self.left_panel if side == "L" else self.right_panel
        v = panel.get_values()

        if abs(v["rpm"]) > 130:
            raise ValueError("Target RPM phải nằm trong -130 ... +130.")
        if min(v["kp"], v["ki"], v["kd"]) < 0:
            raise ValueError("Kp, Ki, Kd không được âm.")
        if v["cpr"] <= 0:
            raise ValueError("CPR phải > 0.")

        return (
            f"SET,{side},{v['rpm']:.3f},"
            f"{v['kp']:.4f},{v['ki']:.4f},{v['kd']:.4f},{v['cpr']:.3f}"
        )

    def apply_params(self):
        try:
            sel = self.select_var.get()
            if sel in ("L", "B"):
                self.send(self.build_set_command("L"))
            if sel in ("R", "B"):
                self.send(self.build_set_command("R"))
            self.write_log(f"[APP] Applied parameters to {sel}")
        except Exception as e:
            messagebox.showerror("Thông số", str(e))

    def start_selected(self):
        try:
            if not self.firmware_seen:
                messagebox.showwarning(
                    "Chưa xác nhận ESP32",
                    "COM đã mở nhưng chưa nhận phản hồi firmware. "
                    "Nhấn GET CFG/PING, kiểm tra OK/CFG/TEL trước khi RUN."
                )
                return
            sel = self.select_var.get()

            # Apply parameters immediately before RUN.
            if sel in ("L", "B"):
                self.send(self.build_set_command("L"))
            if sel in ("R", "B"):
                self.send(self.build_set_command("R"))

            self.send(f"RUN,{sel}")
            self.write_log(f"[APP] RUN {sel}")
        except Exception as e:
            messagebox.showerror("RUN", str(e))

    def stop_selected(self):
        sel = self.select_var.get()
        if self.send_safe(f"STOP,{sel}"):
            self.write_log(f"[APP] STOP {sel}")

    def zero_selected(self):
        sel = self.select_var.get()
        if self.send_safe(f"ZERO,{sel}"):
            self.write_log(f"[APP] ZERO {sel}")

    def heartbeat(self):
        if self.running:
            try:
                if self.ser and self.ser.is_open:
                    self.ser.write(b"PING\n")
            except Exception:
                pass

            self.root.after(300, self.heartbeat)

    def reader_loop(self):
        while self.running and self.ser and self.ser.is_open:
            try:
                raw = self.ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if line:
                    self.rx_queue.put(line)
            except Exception as e:
                self.rx_queue.put(f"[SERIAL_ERROR] {e}")
                break

    def process_rx_queue(self):
        try:
            while True:
                line = self.rx_queue.get_nowait()
                self.handle_line(line)
        except queue.Empty:
            pass

        if self.running:
            self.root.after(50, self.process_rx_queue)

    def handle_line(self, line):
        # Firmware proof, separate from COM port open success.
        if line == "PONG" or line == "READY,DUAL_PID" or line.startswith(("TEL,", "CFG,", "OK,", "ERR,", "SAFE_STOP,")):
            if not self.firmware_seen:
                self.firmware_seen = True
                self.status_var.set(f"ESP32 phản hồi trên {self.port_var.get()} @ {BAUD}")
                self.write_log("[APP] Firmware confirmed (RX active)")
        if line.startswith("CFG,"):
            self.cfg_seen = True
        if line.startswith("TEL,"):
            if not self.telemetry_seen:
                self.telemetry_seen = True
                self.write_log("[RX] TEL stream active; live values are updating")
            try:
                p = line.split(",")
                # TEL,L,tgt,act,pwm,err,count,R,tgt,act,pwm,err,count
                if len(p) >= 13 and p[1] == "L" and p[7] == "R":
                    self.left_panel.update_live(
                        float(p[3]), float(p[4]), float(p[5]), int(p[6])
                    )
                    self.right_panel.update_live(
                        float(p[9]), float(p[10]), float(p[11]), int(p[12])
                    )
                    return
            except Exception:
                pass

        if line != "PONG":
            self.write_log("[RX] " + line)

    def write_log(self, text):
        self.log.insert("end", text + "\n")
        self.log.see("end")

    def on_close(self):
        self.running = False

        try:
            if self.ser and self.ser.is_open:
                self.ser.write(b"STOP,B\n")
                self.ser.flush()
                time.sleep(0.05)
                self.ser.close()
        except Exception:
            pass

        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()

    try:
        style = ttk.Style()
        if "vista" in style.theme_names():
            style.theme_use("vista")
    except Exception:
        pass

    app = DualPIDApp(root)
    root.mainloop()