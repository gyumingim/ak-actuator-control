import serial
import time

ser = serial.Serial("/dev/ttyACM0",115200,timeout=1)

# 1000 ERPM
ser.write(bytes.fromhex(
    "AA 05 49 00 00 03 E8 90 61 BB"
))

time.sleep(2)

# 정지(0 ERPM)
# CRC는 아직 미확인이라 일단 보내지 말고 전원 차단이나 다른 방법으로 정지

ser.close()