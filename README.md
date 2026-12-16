# ak-actuator-control

CubeMars **AK 시리즈 모터**(AK10-9 등)와 아두이노 **서보 3개**를 한 화면에서 움직이는 Python 도구. 자세를 저장해 순서대로 재생할 수 있다.

| 파일 | 내용 |
|---|---|
| `ak_gui.py` | 통합 화면 (tkinter): AK 모터 탭 + 서보 탭 + 동작 순서 재생 |
| `ak_control.py` | AK 모터 시리얼 통신. 단독으로 명령줄에서도 쓴다 |
| `arduino_control.py` | 아두이노 서보 통신 |
| `arduino_servo/arduino_servo.ino` | 아두이노 스케치 (핀 5·6·7) |
| `ak_sequence.json`, `sequence.json` | 저장한 동작 예시 |
| `ak_state.json` | 마지막 목표 각도·속도 (다시 켤 때 복원) |
| `virtual_girlfriend.py` | 별도 실험. 이 파일만 `requirements.txt` 의 google-genai·requests·pygame 을 쓴다 |

## 설치

```bash
git clone https://github.com/gyumingim/ak-actuator-control.git && cd ak-actuator-control
pip install pyserial                   # 모터·서보 제어에 필요 (requirements.txt 에는 빠져 있음)
sudo apt install python3-tk            # Linux
sudo usermod -aG dialout $USER         # 시리얼 권한. 다시 로그인해야 적용
```

1. `arduino_servo/arduino_servo.ino` 를 아두이노에 올린다.
2. 포트를 확인한다: `ls /dev/ttyACM* /dev/ttyUSB*`
3. 다르면 `ak_control.py` 의 `PORT`(기본 `/dev/ttyACM0`)와 `arduino_control.py` 의 `ARDUINO_PORT`(기본 `/dev/ttyACM1`)를 고친다. Windows 는 `COM3` 형식.

## 실행

```bash
python3 ak_gui.py          # 화면
python3 ak_control.py      # 명령줄
```

| 명령 | 뜻 |
|---|---|
| `init` | 지금 위치를 0도로 |
| `rotate 90` | 지금 목표에서 90도 이동 (음수는 반대) |
| `speed 500` | 속도 (전기적 ERPM). 작을수록 느림 |
| `pos` / `stop` / `quit` | 목표 각도 보기 / 정지 / 종료 |

## 통신 형식

- AK 모터: 115200 bps, `0xAA | 길이 | 데이터 | CRC 2바이트 | 0xBB`, CRC-16/XMODEM. 제조사의 "AK Series Module Product Manual v3.2.0" 4.3.2절을 따랐다. 설명서는 CubeMars 홈페이지에서 받는다.
- 서보: 9600 bps, `핀 각도` 한 줄 (예: `5 180`), 응답 `OK ...` / `ERR ...`

## 안전

- 처음에는 부하를 떼고 낮은 속도(`speed 500` 이하)로 시험한다.
- `stop` 은 속도 0 으로 붙잡는 명령이다. **비상 정지는 전원 차단으로** 준비한다.

## 이어서 할 일

1. `requirements.txt` 에 pyserial 추가, `virtual_girlfriend.py` 분리
2. 포트를 실행 인자로 받기
3. 루트의 `arduino_servo.ino` 와 폴더 안의 같은 이름 파일 중 하나만 남기기
4. 모터가 보내는 실제 위치·전류 읽어 화면에 표시
