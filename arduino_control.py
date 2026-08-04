#!/usr/bin/env python3
"""
아두이노 서보 제어 (시리얼).

arduino_servo.ino 와 짝. 명령 형식 "N M\\n" (N=핀 5/6/7, M=각도 0~360).
"""

import time
import threading

import serial

ARDUINO_PORT = "/dev/ttyACM1"   # 보통 AK 모터와 다른 포트. ls /dev/ttyACM* /dev/ttyUSB*
ARDUINO_BAUD = 9600             # 스케치의 Serial.begin 과 일치해야 함

SERVO_PINS = (5, 6, 7)
ANGLE_MIN = 0
ANGLE_MAX = 360

RESET_WAIT = 2.0                # 연결 시 보드 자동 리셋 대기(초)


class ArduinoServo:
    def __init__(self, port=ARDUINO_PORT, baud=ARDUINO_BAUD, logger=print):
        self.ser = serial.Serial(port, baud, timeout=1)
        self.log = logger
        self.angles = {p: 0 for p in SERVO_PINS}
        self.connected_at = time.time()   # 리셋 대기 기준 시각
        self._running = True
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

    def _read_loop(self):
        """아두이노가 보내는 OK/ERR/READY 응답을 로그로 전달."""
        while self._running:
            try:
                line = self.ser.readline()
            except (serial.SerialException, OSError):
                break
            if line:
                try:
                    text = line.decode(errors="replace").strip()
                except Exception:
                    text = repr(line)
                if text:
                    self.log(f"[arduino] {text}")

    def set_angle(self, pin, angle):
        pin = int(pin)
        if pin not in SERVO_PINS:
            raise ValueError(f"지원하지 않는 핀: {pin} (가능: {SERVO_PINS})")
        angle = max(ANGLE_MIN, min(ANGLE_MAX, int(round(float(angle)))))
        self.ser.write(f"{pin} {angle}\n".encode())
        self.angles[pin] = angle
        self.log(f"[servo] pin{pin} -> {angle} deg")
        return angle

    def send_raw(self, line):
        """'N M' 형식 문자열을 그대로 파싱해 전송 (사용자 직접 입력용)."""
        parts = line.split()
        if len(parts) != 2:
            raise ValueError("형식: N M  (예: 5 180)")
        return self.set_angle(parts[0], parts[1])

    def close(self):
        self._running = False
        try:
            self.ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    # 간단한 CLI 테스트:  python3 arduino_control.py [port]
    import sys
    port = sys.argv[1] if len(sys.argv) > 1 else ARDUINO_PORT
    s = ArduinoServo(port)
    print(f"연결: {port} @ {ARDUINO_BAUD}  (보드 리셋 대기...)")
    time.sleep(RESET_WAIT)
    print("명령 입력 (예: '5 180'), quit 종료")
    try:
        while True:
            line = input("> ").strip()
            if line in ("quit", "exit", "q"):
                break
            if not line:
                continue
            try:
                s.send_raw(line)
            except ValueError as e:
                print(e)
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        s.close()
        print("종료.")
