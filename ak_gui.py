#!/usr/bin/env python3
"""
모터/서보 통합 GUI (tkinter).

  탭 1 'AK 모터'      : ak_control.AKMotor (시리얼 서보 모터, 각도/속도 제어)
  탭 2 '아두이노 서보' : arduino_control.ArduinoServo (5/6/7번 핀, 0~360도)

실행:  python3 ak_gui.py
"""

import os
import json
import queue
import threading
import time

import tkinter as tk
from tkinter import ttk, messagebox, filedialog

import ak_control as ak
import arduino_control as ard

SLIDER_MAX = 720      # AK 슬라이더 범위 (-720 ~ +720도). 이를 넘는 값은 입력칸 사용.
SPEED_MIN = 50
SPEED_MAX = 2000

# 동작 시퀀스 저장 파일 (기본)
SEQUENCE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ak_sequence.json")
DEFAULT_DELAY = 2.0   # 동작 간 딜레이(초)


def load_sequence(path=SEQUENCE_FILE):
    """{'delay': float, 'steps': [pose,...]} 로드. 없으면 기본값."""
    try:
        with open(path, "r") as f:
            d = json.load(f)
        delay = float(d.get("delay", DEFAULT_DELAY))
        steps = []
        for p in d.get("steps", []):
            sv = p.get("servos", {}) or {}
            steps.append({
                "ak": (None if p.get("ak") is None else float(p["ak"])),
                "servos": {int(k): int(v) for k, v in sv.items()},
            })
        return delay, steps
    except (OSError, ValueError, KeyError, TypeError):
        return DEFAULT_DELAY, []


def save_sequence(delay, steps, path=SEQUENCE_FILE):
    data = {
        "delay": delay,
        "steps": [
            {"ak": p["ak"], "servos": {str(k): int(v) for k, v in p["servos"].items()}}
            for p in steps
        ],
    }
    with open(path, "w") as f:
        json.dump(data, f, indent=2)


def pose_label(i, pose):
    ak_txt = "-" if pose["ak"] is None else f"{pose['ak']:.0f}"
    sv = pose["servos"]
    sv_txt = "  ".join(f"S{p}={sv.get(p, '-')}" for p in ard.SERVO_PINS)
    return f"{i + 1:2d}.  AK={ak_txt}   {sv_txt}"


# ---- USB VID 로 포트 자동 감지 (ttyACM 번호가 바뀌어도 따라감) ----
ARDUINO_VIDS = {0x2341, 0x2A03}   # Arduino Uno 등 정품 보드
AKMOTOR_VIDS = {0x1A86}           # CH340/CH9102 (AK R-link 어댑터)


def detect_ports():
    """(AK모터 포트, 아두이노 포트) 추정. 못 찾으면 기존 기본값."""
    try:
        from serial.tools import list_ports
        ports = list(list_ports.comports())
    except Exception:
        ports = []
    arduino = next((p.device for p in ports if p.vid in ARDUINO_VIDS), None)
    akmotor = next((p.device for p in ports if p.vid in AKMOTOR_VIDS), None)
    if akmotor is None:  # CH340 으로 못 잡으면, 아두이노가 아닌 USB 시리얼 첫 포트를 AK 로
        akmotor = next((p.device for p in ports
                        if p.vid is not None and p.device != arduino), None)
    return (akmotor or ak.PORT), (arduino or ard.ARDUINO_PORT)


# ===========================================================================
# AK 모터 패널
# ===========================================================================
class AKPanel:
    def __init__(self, parent):
        self.parent = parent
        self.motor = None
        self._syncing = False     # 슬라이더 프로그램 변경 시 콜백 무시용

        pad = dict(padx=6, pady=4)

        # ---- 연결 ----
        conn = ttk.LabelFrame(parent, text="연결")
        self.conn = conn
        conn.pack(fill="x", **pad)
        ttk.Label(conn, text="포트:").grid(row=0, column=0, padx=4, pady=6)
        self.port_var = tk.StringVar(value=detect_ports()[0])
        ttk.Entry(conn, textvariable=self.port_var, width=16).grid(row=0, column=1, padx=4)
        ttk.Button(conn, text="자동", width=4, command=self._auto_port).grid(
            row=0, column=2, padx=2)
        self.connect_btn = ttk.Button(conn, text="연결", command=self.toggle_connect)
        self.connect_btn.grid(row=0, column=3, padx=4)
        self.status_var = tk.StringVar(value="● 연결 안 됨")
        self.status_lbl = ttk.Label(conn, textvariable=self.status_var, foreground="gray")
        self.status_lbl.grid(row=0, column=4, padx=8)

        # ---- 목표 각도 표시 ----
        disp = ttk.LabelFrame(parent, text="목표 각도")
        disp.pack(fill="x", **pad)
        self.target_var = tk.StringVar(value="0.0 °")
        ttk.Label(disp, textvariable=self.target_var,
                  font=("TkDefaultFont", 28, "bold")).pack(pady=6)
        self.slider = ttk.Scale(disp, from_=-SLIDER_MAX, to=SLIDER_MAX,
                                orient="horizontal", command=self._on_slider_move)
        self.slider.pack(fill="x", padx=10, pady=4)
        self.slider.bind("<ButtonRelease-1>", self._on_slider_release)
        rng = ttk.Frame(disp)
        rng.pack(fill="x", padx=10)
        ttk.Label(rng, text=f"-{SLIDER_MAX}°").pack(side="left")
        ttk.Label(rng, text=f"+{SLIDER_MAX}°").pack(side="right")

        # ---- 상대 이동 버튼 ----
        rel = ttk.LabelFrame(parent, text="상대 이동 (도)")
        rel.pack(fill="x", **pad)
        for i, deg in enumerate([-90, -45, -10, -1, 1, 10, 45, 90]):
            ttk.Button(rel, text=f"{deg:+d}", width=5,
                       command=lambda d=deg: self.do_rotate(d)).grid(
                           row=0, column=i, padx=2, pady=6)

        # ---- 절대 이동 ----
        ab = ttk.LabelFrame(parent, text="절대 이동")
        ab.pack(fill="x", **pad)
        self.abs_var = tk.StringVar(value="0")
        ttk.Entry(ab, textvariable=self.abs_var, width=10).grid(row=0, column=0, padx=4, pady=6)
        ttk.Label(ab, text="°").grid(row=0, column=1)
        ttk.Button(ab, text="이동", command=self.do_goto).grid(row=0, column=2, padx=6)

        # ---- 속도 ----
        sp = ttk.LabelFrame(parent, text="속도 (ERPM, 작을수록 느림)")
        sp.pack(fill="x", **pad)
        self.speed_var = tk.IntVar(value=ak.SPEED_ERPM)
        self.speed_scale = ttk.Scale(sp, from_=SPEED_MIN, to=SPEED_MAX, orient="horizontal",
                                     command=self._on_speed_move)
        self.speed_scale.set(ak.SPEED_ERPM)
        self.speed_scale.pack(side="left", fill="x", expand=True, padx=10, pady=8)
        self.speed_scale.bind("<ButtonRelease-1>", self._on_speed_release)
        ttk.Label(sp, textvariable=self.speed_var, width=6).pack(side="left", padx=8)

        # ---- 동작 버튼 ----
        act = ttk.Frame(parent)
        act.pack(fill="x", **pad)
        ttk.Button(act, text="원점설정(임시)", command=lambda: self.do_init(False)).grid(
            row=0, column=0, padx=3, pady=4, sticky="ew")
        ttk.Button(act, text="원점저장(영구)", command=lambda: self.do_init(True)).grid(
            row=0, column=1, padx=3, pady=4, sticky="ew")
        ttk.Button(act, text="제어시작/유지", command=self.do_engage).grid(
            row=1, column=0, padx=3, pady=4, sticky="ew")
        self.stop_btn = tk.Button(act, text="■ 정지", command=self.do_stop,
                                  bg="#c0392b", fg="white", activebackground="#e74c3c")
        self.stop_btn.grid(row=1, column=1, padx=3, pady=4, sticky="ew")
        act.columnconfigure(0, weight=1)
        act.columnconfigure(1, weight=1)

        # ---- 로그 ----
        logf = ttk.LabelFrame(parent, text="로그")
        logf.pack(fill="both", expand=True, **pad)
        self.logbox = tk.Text(logf, height=6, state="disabled", wrap="word")
        sb = ttk.Scrollbar(logf, command=self.logbox.yview)
        self.logbox.configure(yscrollcommand=sb.set)
        self.logbox.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")

        # 시작 시 저장된 각도/속도 표시 (연결 전)
        t, s = ak.load_state()
        self._set_display(t)
        self.speed_var.set(s)
        self._syncing = True
        self.speed_scale.set(s)
        self._syncing = False

        self._set_controls_enabled(False)
        self.log("저장된 목표 각도: %.1f°, 속도: %d ERPM" % (t, s))
        self.log("포트 확인 후 '연결'. 연결해도 모터는 움직이지 않습니다.")

    # ---------------- 로그 / 표시 ----------------
    def log(self, msg):
        def _append():
            self.logbox.configure(state="normal")
            self.logbox.insert("end", msg + "\n")
            self.logbox.see("end")
            self.logbox.configure(state="disabled")
        self.parent.after(0, _append)

    def _set_display(self, deg):
        self.target_var.set(f"{deg:.1f} °")
        self._syncing = True
        self.slider.set(max(-SLIDER_MAX, min(SLIDER_MAX, deg)))
        self._syncing = False

    def _refresh_from_motor(self):
        if self.motor:
            self._set_display(self.motor.target_deg)

    # ---------------- 연결 ----------------
    def _auto_port(self):
        self.port_var.set(detect_ports()[0])
        self.log(f"자동 감지: AK 포트 = {self.port_var.get()}")

    def toggle_connect(self):
        self.disconnect() if self.motor else self.connect()

    def connect(self):
        port = self.port_var.get().strip()
        try:
            self.motor = ak.AKMotor(port=port, logger=self.log)
            self.motor.speed = int(self.speed_var.get())
        except Exception as e:
            self.motor = None
            self.status_var.set("● 연결 실패")
            self.status_lbl.configure(foreground="#c0392b")
            self.log(f"[연결 실패] {e}")
            messagebox.showerror("연결 실패", str(e))
            return
        self.status_var.set(f"● 연결됨 ({port})")
        self.status_lbl.configure(foreground="#27ae60")
        self.connect_btn.configure(text="해제")
        self._set_controls_enabled(True)
        self._refresh_from_motor()
        self.log("연결됨. 모터 정지 상태. '제어시작/유지' 또는 조작 시 제어가 시작됩니다.")

    def disconnect(self):
        if self.motor:
            try:
                self.motor.stop()
                self.motor.close()
            except Exception as e:
                self.log(f"[해제 오류] {e}")
        self.motor = None
        self.status_var.set("● 연결 안 됨")
        self.status_lbl.configure(foreground="gray")
        self.connect_btn.configure(text="연결")
        self._set_controls_enabled(False)
        self.log("연결 해제됨.")

    def _set_controls_enabled(self, on):
        state = "normal" if on else "disabled"
        for w in (self.slider, self.speed_scale, self.stop_btn):
            try:
                w.configure(state=state)
            except tk.TclError:
                pass
        for frame in self.parent.winfo_children():
            if frame is self.conn:
                continue
            for child in frame.winfo_children():
                if isinstance(child, (ttk.Button, ttk.Entry)):
                    child.configure(state=state)
        self.connect_btn.configure(state="normal")

    # ---------------- 동작 핸들러 ----------------
    def _guard(self):
        if self.motor is None:
            self.log("먼저 연결하세요.")
            return False
        return True

    def do_rotate(self, deg):
        if not self._guard():
            return
        try:
            self.motor.rotate(float(deg))
            self._refresh_from_motor()
        except Exception as e:
            self.log(f"[오류] {e}")

    def do_goto(self):
        if not self._guard():
            return
        try:
            self.motor.goto(float(self.abs_var.get()))
            self._refresh_from_motor()
        except ValueError:
            self.log("절대 이동: 숫자를 입력하세요.")
        except Exception as e:
            self.log(f"[오류] {e}")

    def do_init(self, permanent):
        if not self._guard():
            return
        if permanent and not messagebox.askyesno(
                "영구 원점 저장",
                "모터 플래시에 원점을 저장합니다.\n"
                "(플래시 쓰기는 자주 하지 마세요)\n계속할까요?"):
            return
        try:
            self.motor.init(permanent)
            self._refresh_from_motor()
        except Exception as e:
            self.log(f"[오류] {e}")

    def do_engage(self):
        if not self._guard():
            return
        try:
            self.motor.engage()
        except Exception as e:
            self.log(f"[오류] {e}")

    def do_stop(self):
        if not self._guard():
            return
        try:
            self.motor.stop()
        except Exception as e:
            self.log(f"[오류] {e}")

    # ---------------- 슬라이더/속도 콜백 ----------------
    def _on_slider_move(self, val):
        if self._syncing:
            return
        self.target_var.set(f"{float(val):.1f} °")

    def _on_slider_release(self, _evt):
        if self.motor is None:
            self._refresh_from_motor()
            return
        self.motor.goto(round(float(self.slider.get()), 1))
        self._refresh_from_motor()

    def _on_speed_move(self, val):
        self.speed_var.set(int(float(val)))

    def _on_speed_release(self, _evt):
        if self.motor:
            self.motor.set_speed(int(float(self.speed_scale.get())))


# ===========================================================================
# 아두이노 서보 패널
# ===========================================================================
class ServoPanel:
    def __init__(self, parent):
        self.parent = parent
        self.servo = None
        self._syncing = False

        pad = dict(padx=6, pady=4)

        # ---- 연결 ----
        conn = ttk.LabelFrame(parent, text="연결 (아두이노)")
        self.conn = conn
        conn.pack(fill="x", **pad)
        ttk.Label(conn, text="포트:").grid(row=0, column=0, padx=4, pady=6)
        self.port_var = tk.StringVar(value=detect_ports()[1])
        ttk.Entry(conn, textvariable=self.port_var, width=16).grid(row=0, column=1, padx=4)
        ttk.Button(conn, text="자동", width=4, command=self._auto_port).grid(
            row=0, column=2, padx=2)
        self.connect_btn = ttk.Button(conn, text="연결", command=self.toggle_connect)
        self.connect_btn.grid(row=0, column=3, padx=4)
        self.status_var = tk.StringVar(value="● 연결 안 됨")
        self.status_lbl = ttk.Label(conn, textvariable=self.status_var, foreground="gray")
        self.status_lbl.grid(row=0, column=4, padx=8)

        # ---- 직접 명령 (N M) ----
        dc = ttk.LabelFrame(parent, text="직접 명령  (형식: N M   예: 5 180)")
        dc.pack(fill="x", **pad)
        self.cmd_var = tk.StringVar(value="5 180")
        ent = ttk.Entry(dc, textvariable=self.cmd_var, width=16)
        ent.grid(row=0, column=0, padx=4, pady=6)
        ent.bind("<Return>", lambda _e: self.do_send_raw())
        ttk.Button(dc, text="전송", command=self.do_send_raw).grid(row=0, column=1, padx=6)

        # ---- 핀별 슬라이더 ----
        pf = ttk.LabelFrame(parent, text="핀별 각도 (0 ~ 360)")
        pf.pack(fill="x", **pad)
        self.sliders = {}
        self.val_vars = {}
        for r, pin in enumerate(ard.SERVO_PINS):
            ttk.Label(pf, text=f"핀 {pin}", width=6).grid(row=r, column=0, padx=4, pady=8)
            s = ttk.Scale(pf, from_=ard.ANGLE_MIN, to=ard.ANGLE_MAX, orient="horizontal",
                          command=lambda v, p=pin: self._on_slider_move(p, v))
            s.grid(row=r, column=1, sticky="ew", padx=6)
            s.bind("<ButtonRelease-1>", lambda _e, p=pin: self._on_slider_release(p))
            vv = tk.IntVar(value=0)
            ttk.Label(pf, textvariable=vv, width=5).grid(row=r, column=2, padx=6)
            self.sliders[pin] = s
            self.val_vars[pin] = vv
        pf.columnconfigure(1, weight=1)

        # ---- 로그 ----
        logf = ttk.LabelFrame(parent, text="로그")
        logf.pack(fill="both", expand=True, **pad)
        self.logbox = tk.Text(logf, height=8, state="disabled", wrap="word")
        sb = ttk.Scrollbar(logf, command=self.logbox.yview)
        self.logbox.configure(yscrollcommand=sb.set)
        self.logbox.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")

        self._set_controls_enabled(False)
        self.log("arduino_servo.ino 업로드 후 포트 지정하고 '연결'.")
        self.log("포트 확인:  ls /dev/ttyACM* /dev/ttyUSB*")

    # ---------------- 로그 ----------------
    def log(self, msg):
        def _append():
            self.logbox.configure(state="normal")
            self.logbox.insert("end", msg + "\n")
            self.logbox.see("end")
            self.logbox.configure(state="disabled")
        self.parent.after(0, _append)

    def _sync_pin(self, pin, ang):
        if pin not in self.sliders:
            return
        self._syncing = True
        self.sliders[pin].set(ang)
        self.val_vars[pin].set(int(ang))
        self._syncing = False

    # ---------------- 연결 ----------------
    def _auto_port(self):
        self.port_var.set(detect_ports()[1])
        self.log(f"자동 감지: 아두이노 포트 = {self.port_var.get()}")

    def toggle_connect(self):
        self.disconnect() if self.servo else self.connect()

    def connect(self):
        port = self.port_var.get().strip()
        try:
            self.servo = ard.ArduinoServo(port=port, logger=self.log)
        except Exception as e:
            self.servo = None
            self.status_var.set("● 연결 실패")
            self.status_lbl.configure(foreground="#c0392b")
            self.log(f"[연결 실패] {e}")
            messagebox.showerror("연결 실패", str(e))
            return
        self.status_var.set(f"● 리셋 대기... ({port})")
        self.status_lbl.configure(foreground="#e67e22")
        self.connect_btn.configure(text="해제")
        self.log(f"연결됨. 보드 리셋 대기 약 {ard.RESET_WAIT:.0f}초...")
        self.parent.after(int(ard.RESET_WAIT * 1000), self._after_reset)

    def _after_reset(self):
        if self.servo is None:
            return
        self.status_var.set(f"● 연결됨 ({self.port_var.get().strip()})")
        self.status_lbl.configure(foreground="#27ae60")
        self._set_controls_enabled(True)
        self.log("준비 완료. 'N M' 직접명령 또는 슬라이더로 제어하세요.")

    def disconnect(self):
        if self.servo:
            try:
                self.servo.close()
            except Exception as e:
                self.log(f"[해제 오류] {e}")
        self.servo = None
        self.status_var.set("● 연결 안 됨")
        self.status_lbl.configure(foreground="gray")
        self.connect_btn.configure(text="연결")
        self._set_controls_enabled(False)
        self.log("연결 해제됨.")

    def _set_controls_enabled(self, on):
        state = "normal" if on else "disabled"
        for frame in self.parent.winfo_children():
            if frame is self.conn:
                continue
            for child in frame.winfo_children():
                if isinstance(child, (ttk.Button, ttk.Entry, ttk.Scale)):
                    try:
                        child.configure(state=state)
                    except tk.TclError:
                        pass
        self.connect_btn.configure(state="normal")

    # ---------------- 동작 핸들러 ----------------
    def _guard(self):
        if self.servo is None:
            self.log("먼저 연결하세요.")
            return False
        return True

    def do_send_raw(self):
        if not self._guard():
            return
        try:
            ang = self.servo.send_raw(self.cmd_var.get())
            pin = int(self.cmd_var.get().split()[0])
            self._sync_pin(pin, ang)
        except ValueError as e:
            self.log(str(e))
        except Exception as e:
            self.log(f"[오류] {e}")

    def _on_slider_move(self, pin, val):
        if self._syncing:
            return
        self.val_vars[pin].set(int(float(val)))

    def _on_slider_release(self, pin):
        if self.servo is None:
            return
        try:
            ang = self.servo.set_angle(pin, int(float(self.sliders[pin].get())))
            self._sync_pin(pin, ang)
        except Exception as e:
            self.log(f"[오류] {e}")


# ===========================================================================
# 동작 시퀀스 패널
# ===========================================================================
class MotionPanel:
    def __init__(self, parent, ak_panel, servo_panel):
        self.parent = parent
        self.ak_panel = ak_panel        # .motor 를 동작 시점에 읽음
        self.servo_panel = servo_panel  # .servo 를 동작 시점에 읽음
        self._syncing = False
        self.stop_event = threading.Event()
        self.replay_thread = None
        self._log_queue = queue.Queue()   # worker -> main 스레드 로그 전달
        self._current_step = None         # worker 가 갱신, main 이 하이라이트

        self.delay, self.steps = load_sequence()

        pad = dict(padx=6, pady=4)

        # ---- 자세 편집 (통합) ----
        ed = ttk.LabelFrame(parent, text="자세 편집 (통합)  — 슬라이더로 맞추면 연결된 모터가 이동")
        ed.pack(fill="x", **pad)

        # AK 절대각
        akf = ttk.Frame(ed)
        akf.pack(fill="x", padx=6, pady=4)
        ttk.Label(akf, text="AK 절대각:", width=10).pack(side="left")
        self.ak_var = tk.StringVar(value="0")
        ent = ttk.Entry(akf, textvariable=self.ak_var, width=8)
        ent.pack(side="left")
        ent.bind("<Return>", lambda _e: self.apply_ak())
        ttk.Label(akf, text="°").pack(side="left")
        ttk.Button(akf, text="적용", width=5, command=self.apply_ak).pack(side="left", padx=4)
        self.ak_slider = ttk.Scale(akf, from_=-SLIDER_MAX, to=SLIDER_MAX,
                                   orient="horizontal", command=self._on_ak_move)
        self.ak_slider.pack(side="left", fill="x", expand=True, padx=6)
        self.ak_slider.bind("<ButtonRelease-1>", lambda _e: self.apply_ak(from_slider=True))

        # 서보 5/6/7
        self.servo_vars = {}
        self.servo_sliders = {}
        for pin in ard.SERVO_PINS:
            row = ttk.Frame(ed)
            row.pack(fill="x", padx=6, pady=2)
            ttk.Label(row, text=f"서보 {pin}:", width=10).pack(side="left")
            s = ttk.Scale(row, from_=ard.ANGLE_MIN, to=ard.ANGLE_MAX, orient="horizontal",
                          command=lambda v, p=pin: self._on_servo_move(p, v))
            s.pack(side="left", fill="x", expand=True, padx=6)
            s.bind("<ButtonRelease-1>", lambda _e, p=pin: self.apply_servo(p))
            vv = tk.IntVar(value=0)
            ttk.Label(row, textvariable=vv, width=5).pack(side="left")
            self.servo_vars[pin] = vv
            self.servo_sliders[pin] = s

        btns = ttk.Frame(ed)
        btns.pack(fill="x", padx=6, pady=6)
        ttk.Button(btns, text="현재 모터값 불러오기",
                   command=self.load_current).pack(side="left", padx=3)
        ttk.Button(btns, text="＋ 현재 자세 저장",
                   command=self.save_pose).pack(side="left", padx=3)

        # ---- 동작 목록 ----
        lf = ttk.LabelFrame(parent, text="동작 목록 (순서대로 재생)")
        lf.pack(fill="both", expand=True, **pad)
        listrow = ttk.Frame(lf)
        listrow.pack(fill="both", expand=True, padx=6, pady=4)
        self.listbox = tk.Listbox(listrow, height=7, font=("TkFixedFont", 10),
                                  activestyle="none", exportselection=False)
        lsb = ttk.Scrollbar(listrow, command=self.listbox.yview)
        self.listbox.configure(yscrollcommand=lsb.set)
        self.listbox.pack(side="left", fill="both", expand=True)
        lsb.pack(side="right", fill="y")

        lb = ttk.Frame(lf)
        lb.pack(fill="x", padx=6, pady=4)
        ttk.Button(lb, text="선택 삭제", command=self.delete_selected).pack(side="left", padx=2)
        ttk.Button(lb, text="▲위로", command=lambda: self.move_selected(-1)).pack(side="left", padx=2)
        ttk.Button(lb, text="▼아래로", command=lambda: self.move_selected(1)).pack(side="left", padx=2)
        ttk.Button(lb, text="전체삭제", command=self.clear_all).pack(side="left", padx=2)
        ttk.Button(lb, text="파일 저장", command=self.save_to_file).pack(side="right", padx=2)
        ttk.Button(lb, text="열기", command=self.open_from_file).pack(side="right", padx=2)

        # ---- 재생 ----
        rp = ttk.LabelFrame(parent, text="재생")
        rp.pack(fill="x", **pad)
        ttk.Label(rp, text="딜레이:").pack(side="left", padx=4, pady=6)
        self.delay_var = tk.StringVar(value=str(self.delay))
        ttk.Entry(rp, textvariable=self.delay_var, width=6).pack(side="left")
        ttk.Label(rp, text="초").pack(side="left", padx=(0, 8))
        self.replay_btn = ttk.Button(rp, text="▶ Replay", command=self.do_replay)
        self.replay_btn.pack(side="left", padx=4)
        self.stop_btn = tk.Button(rp, text="■ 정지", command=self.do_stop,
                                  bg="#c0392b", fg="white", activebackground="#e74c3c",
                                  state="disabled")
        self.stop_btn.pack(side="left", padx=4)

        # ---- 로그 ----
        logf = ttk.LabelFrame(parent, text="로그")
        logf.pack(fill="both", expand=True, **pad)
        self.logbox = tk.Text(logf, height=5, state="disabled", wrap="word")
        sb = ttk.Scrollbar(logf, command=self.logbox.yview)
        self.logbox.configure(yscrollcommand=sb.set)
        self.logbox.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")

        self._refresh_list()
        self.log(f"동작 {len(self.steps)}개 로드됨. 슬라이더로 자세 만들고 '저장', Replay로 재생.")

    # ---------------- 로그 / 목록 ----------------
    def _append_log(self, msg):
        self.logbox.configure(state="normal")
        self.logbox.insert("end", msg + "\n")
        self.logbox.see("end")
        self.logbox.configure(state="disabled")

    def log(self, msg):
        """메인 스레드에서 호출."""
        self.parent.after(0, lambda: self._append_log(msg))

    def _qlog(self, msg):
        """worker 스레드에서 호출 — 큐에 넣고 main 의 poll 이 출력."""
        self._log_queue.put(msg)

    def _refresh_list(self):
        self.listbox.delete(0, "end")
        for i, pose in enumerate(self.steps):
            self.listbox.insert("end", pose_label(i, pose))

    def _autosave(self):
        try:
            save_sequence(self.delay, self.steps)
        except OSError as e:
            self.log(f"[저장 오류] {e}")

    # ---------------- 자세 편집 ----------------
    def _on_ak_move(self, val):
        if self._syncing:
            return
        self.ak_var.set(f"{float(val):.0f}")

    def _on_servo_move(self, pin, val):
        if self._syncing:
            return
        self.servo_vars[pin].set(int(float(val)))

    def apply_ak(self, from_slider=False):
        try:
            val = float(self.ak_slider.get()) if from_slider else float(self.ak_var.get())
        except (ValueError, tk.TclError):
            self.log("AK 각도: 숫자를 입력하세요.")
            return
        self._syncing = True
        self.ak_var.set(f"{val:.0f}")
        self.ak_slider.set(max(-SLIDER_MAX, min(SLIDER_MAX, val)))
        self._syncing = False
        m = self.ak_panel.motor
        if m:
            m.goto(val)
        else:
            self.log("(AK 미연결 - 값만 설정)")

    def apply_servo(self, pin):
        ang = int(float(self.servo_sliders[pin].get()))
        self.servo_vars[pin].set(ang)
        s = self.servo_panel.servo
        if s:
            try:
                s.set_angle(pin, ang)
            except Exception as e:
                self.log(f"[오류] {e}")
        else:
            self.log("(서보 미연결 - 값만 설정)")

    def load_current(self):
        m = self.ak_panel.motor
        s = self.servo_panel.servo
        self._syncing = True
        if m:
            self.ak_var.set(f"{m.target_deg:.0f}")
            self.ak_slider.set(max(-SLIDER_MAX, min(SLIDER_MAX, m.target_deg)))
        if s:
            for pin in ard.SERVO_PINS:
                ang = s.angles.get(pin, 0)
                self.servo_vars[pin].set(ang)
                self.servo_sliders[pin].set(ang)
        self._syncing = False
        self.log("현재 모터/서보 값을 편집기로 불러왔습니다.")

    def _editor_pose(self):
        try:
            ak_val = float(self.ak_var.get())
        except (ValueError, tk.TclError):
            ak_val = None
        servos = {p: int(self.servo_vars[p].get()) for p in ard.SERVO_PINS}
        return {"ak": ak_val, "servos": servos}

    def save_pose(self):
        pose = self._editor_pose()
        self.steps.append(pose)
        self._refresh_list()
        self.listbox.see("end")
        self._autosave()
        self.log(f"동작 {len(self.steps)} 저장: {pose_label(len(self.steps) - 1, pose).strip()}")

    # ---------------- 목록 조작 ----------------
    def _selected_index(self):
        sel = self.listbox.curselection()
        return sel[0] if sel else None

    def delete_selected(self):
        i = self._selected_index()
        if i is None:
            self.log("삭제할 동작을 선택하세요.")
            return
        self.steps.pop(i)
        self._refresh_list()
        if self.steps:
            self.listbox.selection_set(min(i, len(self.steps) - 1))
        self._autosave()
        self.log(f"동작 {i + 1} 삭제됨.")

    def move_selected(self, direction):
        i = self._selected_index()
        if i is None:
            return
        j = i + direction
        if not (0 <= j < len(self.steps)):
            return
        self.steps[i], self.steps[j] = self.steps[j], self.steps[i]
        self._refresh_list()
        self.listbox.selection_set(j)
        self._autosave()

    def clear_all(self):
        if not self.steps:
            return
        if not messagebox.askyesno("전체 삭제", "모든 동작을 삭제할까요?"):
            return
        self.steps = []
        self._refresh_list()
        self._autosave()
        self.log("전체 삭제됨.")

    def save_to_file(self):
        path = filedialog.asksaveasfilename(
            defaultextension=".json", initialfile="sequence.json",
            filetypes=[("JSON", "*.json")])
        if not path:
            return
        try:
            save_sequence(self.delay, self.steps, path)
            self.log(f"저장: {path}")
        except OSError as e:
            self.log(f"[저장 오류] {e}")

    def open_from_file(self):
        path = filedialog.askopenfilename(filetypes=[("JSON", "*.json")])
        if not path:
            return
        self.delay, self.steps = load_sequence(path)
        self.delay_var.set(str(self.delay))
        self._refresh_list()
        self._autosave()
        self.log(f"열기: {path}  (동작 {len(self.steps)}개)")

    # ---------------- 재생 ----------------
    def do_replay(self):
        if not self.steps:
            self.log("저장된 동작이 없습니다.")
            return
        if self.replay_thread and self.replay_thread.is_alive():
            return
        try:
            self.delay = float(self.delay_var.get())
        except ValueError:
            self.delay = DEFAULT_DELAY
            self.delay_var.set(str(self.delay))
        self._autosave()
        self.stop_event.clear()
        self._current_step = None
        self._set_running(True)
        self._append_log(f"[replay] 시작: 동작 {len(self.steps)}개, 딜레이 {self.delay}초")
        self.replay_thread = threading.Thread(
            target=self._replay_worker, args=(list(self.steps), self.delay), daemon=True)
        self.replay_thread.start()
        self.parent.after(80, self._poll_replay)

    def do_stop(self):
        self.stop_event.set()
        self.log("[replay] 정지 요청됨.")

    def stop_replay(self):
        """창 종료 시 호출."""
        self.stop_event.set()

    def _set_running(self, on):
        self.replay_btn.configure(state="disabled" if on else "normal")
        self.stop_btn.configure(state="normal" if on else "disabled")

    def _highlight(self, i):
        self.listbox.selection_clear(0, "end")
        self.listbox.selection_set(i)
        self.listbox.see(i)

    def _apply_pose(self, pose):
        """worker 스레드 실행. tkinter 호출 금지 — 모터 명령 + _qlog 만."""
        m = self.ak_panel.motor
        if pose["ak"] is not None:
            if m:
                m.goto(pose["ak"])
            else:
                self._qlog("[replay] AK 미연결 - AK 생략")
        s = self.servo_panel.servo
        if s:
            for pin in ard.SERVO_PINS:
                if pin in pose["servos"]:
                    try:
                        s.set_angle(pin, pose["servos"][pin])
                    except Exception as e:
                        self._qlog(f"[replay] 서보{pin} 오류: {e}")
        else:
            self._qlog("[replay] 서보 미연결 - 서보 생략")

    def _replay_worker(self, steps, delay):
        """별도 스레드. tkinter 를 직접 만지지 않는다."""
        for i, pose in enumerate(steps):
            if self.stop_event.is_set():
                break
            self._current_step = i
            self._qlog(f"[replay] 동작 {i + 1}/{len(steps)} 적용")
            self._apply_pose(pose)
            waited = 0.0
            while waited < delay:
                if self.stop_event.is_set():
                    break
                time.sleep(0.05)
                waited += 0.05

    def _poll_replay(self):
        """메인 스레드. 큐 로그 출력 + 현재 단계 하이라이트 + 종료 처리."""
        while not self._log_queue.empty():
            self._append_log(self._log_queue.get())
        if self._current_step is not None:
            self._highlight(self._current_step)
        if self.replay_thread and self.replay_thread.is_alive():
            self.parent.after(80, self._poll_replay)
            return
        # 종료
        while not self._log_queue.empty():
            self._append_log(self._log_queue.get())
        self._set_running(False)
        self._current_step = None
        if self.stop_event.is_set():
            self._append_log("[replay] 중단됨 (현재 자세 유지).")
        else:
            self._append_log("[replay] 완료 — 마지막 자세 유지.")


# ===========================================================================
# 메인 앱 (탭 호스트)
# ===========================================================================
class App:
    def __init__(self, root):
        self.root = root
        root.title("모터 / 서보 제어")
        root.minsize(470, 640)

        nb = ttk.Notebook(root)
        nb.pack(fill="both", expand=True)

        ak_tab = ttk.Frame(nb)
        nb.add(ak_tab, text="AK 모터")
        self.ak = AKPanel(ak_tab)

        servo_tab = ttk.Frame(nb)
        nb.add(servo_tab, text="아두이노 서보")
        self.servo = ServoPanel(servo_tab)

        motion_tab = ttk.Frame(nb)
        nb.add(motion_tab, text="동작")
        self.motion = MotionPanel(motion_tab, self.ak, self.servo)

        root.protocol("WM_DELETE_WINDOW", self.on_close)

    def on_close(self):
        try:
            self.motion.stop_replay()
        except Exception:
            pass
        for panel in (self.ak, self.servo):
            try:
                panel.disconnect()
            except Exception:
                pass
        self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
