#!/usr/bin/env python3
"""
CubeMars AK 시리즈 (AK10-9 등) 시리얼 서보 제어.

지원 명령:
    init           현재 위치를 0도(원점)로 인식
    rotate <deg>   현재 목표에서 deg 만큼 상대 이동 (음수면 반대 방향)
    speed <erpm>   이동 속도(전기적 ERPM) 변경 — 작을수록 느림
    stop           정지(속도 0으로 잡아 둠)
    pos            누적 목표 각도 출력
    quit           종료

프로토콜 출처: "AK Series Module Product Manual v3.2.0"
  4.3.2 Serial Port Message Protocol / 4.3.2.2 Control commands
  프레임 = 0xAA | LEN | DATA... | CRC_hi CRC_lo | 0xBB
  CRC    = CRC-16/XMODEM (poly 0x1021, init 0x0000), DATA 구간에 대해 계산
"""

import os
import json
import time
import threading

import serial

# ----------------------------------------------------------------------------
# 사용자 설정
# ----------------------------------------------------------------------------
PORT = "/dev/ttyACM0"
BAUD = 115200

# 누적 목표 각도/속도를 저장할 파일 (프로그램 재시작 시 복원용)
STATE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ak_state.json")

SPEED_ERPM = 500        # 이동 속도 (전기적 ERPM). 작을수록 느림. (예제 매뉴얼값은 5000)
ACCEL      = 5000       # 가감속 (ERPM/s 단위). 작을수록 더 부드럽게 출발/정지.

# 위치 스케일: pos-velocity 모드에서 position 값 = 각도(deg) * DEG_SCALE
#   매뉴얼 예제: 0x0002BF20(=180000) -> 180도  => 1도 = 1000.
#   만약 실제 회전량이 10배 많거나 적으면 이 값을 10000 또는 100 등으로 조정.
DEG_SCALE = 1000

SEND_PERIOD = 0.05      # 위치 명령 재전송 주기(초). 펌웨어 통신 타임아웃 대비 keepalive.

# ----------------------------------------------------------------------------
# 명령 ID (serial Data Frame Definition, 매뉴얼 4.3.2)
# ----------------------------------------------------------------------------
COMM_SET_RPM        = 0x49   # 73  속도 루프
COMM_SET_POS        = 0x4A   # 74  위치 루프 (속도/가속 최대)
COMM_SET_POS_SPD    = 0x3C   # 60  위치-속도 루프 (속도/가속 지정 가능)
COMM_SET_POS_ORIGIN = 0x40   # 64  원점 설정 (0=임시, 1=영구저장)


# ----------------------------------------------------------------------------
# CRC-16/XMODEM  (매뉴얼 4.3.2.3 의 crc16_tab 와 동일)
# ----------------------------------------------------------------------------
def _make_crc_table():
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
        table.append(crc)
    return table


_CRC_TAB = _make_crc_table()


def crc16(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = ((crc << 8) ^ _CRC_TAB[((crc >> 8) ^ b) & 0xFF]) & 0xFFFF
    return crc


# ----------------------------------------------------------------------------
# 프레임 빌더
# ----------------------------------------------------------------------------
def _i32(val: int) -> bytes:
    """big-endian int32 (음수는 2의 보수)."""
    val &= 0xFFFFFFFF
    return bytes([(val >> 24) & 0xFF, (val >> 16) & 0xFF,
                  (val >> 8) & 0xFF, val & 0xFF])


def build_frame(payload: bytes) -> bytes:
    crc = crc16(payload)
    return (bytes([0xAA, len(payload)]) + payload +
            bytes([(crc >> 8) & 0xFF, crc & 0xFF, 0xBB]))


def frame_set_origin(permanent: bool = False) -> bytes:
    return build_frame(bytes([COMM_SET_POS_ORIGIN, 1 if permanent else 0]))


def frame_pos_spd(deg: float, speed_erpm: int, accel: int) -> bytes:
    payload = bytes([COMM_SET_POS_SPD]) + \
        _i32(round(deg * DEG_SCALE)) + \
        _i32(round(speed_erpm)) + \
        _i32(round(accel))
    return build_frame(payload)


def frame_set_rpm(erpm: int) -> bytes:
    return build_frame(bytes([COMM_SET_RPM]) + _i32(round(erpm)))


# ----------------------------------------------------------------------------
# 컨트롤러
# ----------------------------------------------------------------------------
def load_state():
    """저장된 누적 각도/속도를 읽어온다. 없으면 기본값."""
    try:
        with open(STATE_FILE, "r") as f:
            d = json.load(f)
        return float(d.get("target_deg", 0.0)), int(d.get("speed", SPEED_ERPM))
    except (OSError, ValueError, KeyError):
        return 0.0, SPEED_ERPM


def save_state(target_deg: float, speed: int):
    try:
        with open(STATE_FILE, "w") as f:
            json.dump({"target_deg": target_deg, "speed": speed}, f)
    except OSError:
        pass


class AKMotor:
    def __init__(self, port=PORT, baud=BAUD, logger=print):
        self.ser = serial.Serial(port, baud, timeout=1)
        self.log = logger
        # 저장된 상태 복원 (프로그램 재시작 후에도 동일한 누적 각도 유지)
        self.target_deg, self.speed = load_state()
        # 연결만으로는 모터에 명령을 보내지 않는다 (재시작 시 "가만히 둠").
        # 사용자가 첫 조작(rotate/engage/init)을 할 때부터 keepalive 가 동작.
        self._frame = None
        self._lock = threading.Lock()          # _frame 보호용
        self._write_lock = threading.Lock()    # 시리얼 write 직렬화 (스레드 충돌 방지)
        self._running = True
        self._thread = threading.Thread(target=self._sender, daemon=True)
        self._thread.start()

    def _send(self, frame: bytes):
        with self._write_lock:
            self.ser.write(frame)

    def _sender(self):
        """위치 명령을 주기적으로 재전송 (펌웨어 명령 타임아웃 대비 + 위치 유지)."""
        while self._running:
            with self._lock:
                frame = self._frame
            if frame is not None:
                try:
                    self._send(frame)
                except serial.SerialException:
                    break
            time.sleep(SEND_PERIOD)

    # --- 공개 명령 ---
    def init(self, permanent=False):
        """현재 위치를 0도(원점)로 설정. permanent=True면 모터 플래시에 영구 저장."""
        with self._lock:
            self._frame = None          # 원점 설정 중에는 반복 전송 중단
        self._send(frame_set_origin(permanent))
        time.sleep(0.1)
        self.target_deg = 0.0
        save_state(self.target_deg, self.speed)
        with self._lock:
            self._frame = frame_pos_spd(0.0, self.speed, ACCEL)  # 0도 유지
        self.log(f"[init] 원점 설정 완료 ({'영구저장(플래시)' if permanent else '임시'}), target=0.0deg")

    def rotate(self, delta_deg: float):
        """현재 목표에서 delta_deg 만큼 상대 이동 (음수=반대방향)."""
        self.target_deg += delta_deg
        save_state(self.target_deg, self.speed)
        with self._lock:
            self._frame = frame_pos_spd(self.target_deg, self.speed, ACCEL)
        self.log(f"[rotate] {delta_deg:+.1f}deg -> target={self.target_deg:.1f}deg "
                 f"@ {self.speed} ERPM")

    def goto(self, abs_deg: float):
        """절대 목표 각도로 이동 (원점 기준)."""
        self.rotate(abs_deg - self.target_deg)

    def engage(self):
        """현재 누적 목표 각도로 제어 시작/유지. 재연결 후 명시적 활성화용."""
        with self._lock:
            self._frame = frame_pos_spd(self.target_deg, self.speed, ACCEL)
        self.log(f"[engage] target={self.target_deg:.1f}deg 유지 시작")

    def set_speed(self, erpm: int):
        self.speed = int(erpm)
        save_state(self.target_deg, self.speed)
        with self._lock:
            if self._frame is not None:
                self._frame = frame_pos_spd(self.target_deg, self.speed, ACCEL)
        self.log(f"[speed] {self.speed} ERPM")

    def stop(self):
        """속도 0으로 잡아 정지(위치 유지)."""
        with self._lock:
            self._frame = frame_set_rpm(0)
        self.log("[stop] 속도 0")

    def close(self):
        save_state(self.target_deg, self.speed)
        self._running = False
        self._thread.join(timeout=1)
        self.ser.close()


HELP = """명령:
  init [save]     현재 위치를 0도로 설정 (save = 모터 플래시에 영구저장)
  rotate <deg>    deg 만큼 상대 이동 (예: rotate 90, rotate -45)
  goto <deg>      원점 기준 절대 각도로 이동
  engage          저장된 목표 각도로 제어 시작/유지 (재연결 후)
  speed <erpm>    속도 변경 (예: speed 300)  작을수록 느림
  stop            정지
  pos             현재 목표 각도 표시
  quit / exit     종료
"""


def repl():
    m = AKMotor()
    print(f"연결: {PORT} @ {BAUD}")
    print(HELP)
    try:
        while True:
            try:
                line = input("> ").strip()
            except EOFError:
                break
            if not line:
                continue
            parts = line.split()
            cmd = parts[0].lower()

            if cmd in ("quit", "exit", "q"):
                break
            elif cmd == "init":
                permanent = len(parts) > 1 and parts[1].lower() in ("save", "perm", "1")
                m.init(permanent)
            elif cmd == "rotate":
                if len(parts) < 2:
                    print("사용법: rotate <deg>")
                    continue
                m.rotate(float(parts[1]))
            elif cmd == "goto":
                if len(parts) < 2:
                    print("사용법: goto <deg>")
                    continue
                m.goto(float(parts[1]))
            elif cmd == "engage":
                m.engage()
            elif cmd == "speed":
                if len(parts) < 2:
                    print("사용법: speed <erpm>")
                    continue
                m.set_speed(float(parts[1]))
            elif cmd == "stop":
                m.stop()
            elif cmd == "pos":
                print(f"target = {m.target_deg:.1f} deg")
            elif cmd in ("help", "?", "h"):
                print(HELP)
            else:
                print(f"알 수 없는 명령: {cmd}")
    finally:
        m.stop()
        time.sleep(0.1)
        m.close()
        print("종료.")


if __name__ == "__main__":
    repl()
