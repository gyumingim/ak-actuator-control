/*
 * arduino_servo.ino - 시리얼로 서보 제어
 *
 * 명령 형식 (한 줄):  "N M\n"
 *   N = 핀 번호 (5, 6, 7 중 하나)
 *   M = 각도 (0 ~ 360)
 * 예) "5 180"  -> 5번 핀 서보를 180도로
 *
 * 응답: "OK <pin> <ang>"  또는  "ERR ..."
 *
 * 360도 포지션 서보 기준. writeMicroseconds 로 0~360도를 펄스폭에 매핑한다.
 * 실제 서보가 끝까지 안 가거나 넘치면 MIN_US / MAX_US 를 조정하세요.
 */

#include <Servo.h>

const int  MIN_US  = 500;     // 0도 펄스폭(us)   - 서보에 맞게 조정
const int  MAX_US  = 2500;    // 360도 펄스폭(us) - 서보에 맞게 조정
const long MAX_DEG = 360;     // 입력 각도 최대

const int PINS[] = {5, 6, 7}; // 지원 핀
const int NPINS  = sizeof(PINS) / sizeof(PINS[0]);
Servo servos[NPINS];

int pinIndex(int pin) {
  for (int i = 0; i < NPINS; i++) {
    if (PINS[i] == pin) return i;
  }
  return -1;
}

void handleLine(char *s) {
  int pin, ang;
  if (sscanf(s, "%d %d", &pin, &ang) != 2) {
    Serial.print("ERR parse: ");
    Serial.println(s);
    return;
  }
  int idx = pinIndex(pin);
  if (idx < 0) {
    Serial.print("ERR pin ");
    Serial.println(pin);
    return;
  }
  if (ang < 0)        ang = 0;
  if (ang > MAX_DEG)  ang = MAX_DEG;

  int us = map(ang, 0, MAX_DEG, MIN_US, MAX_US);
  servos[idx].writeMicroseconds(us);

  Serial.print("OK ");
  Serial.print(pin);
  Serial.print(" ");
  Serial.println(ang);
}

void setup() {
  Serial.begin(9600);
  for (int i = 0; i < NPINS; i++) {
    servos[i].attach(PINS[i], MIN_US, MAX_US);
  }
  Serial.println("READY pins 5,6,7 range 0-360");
}

void loop() {
  static char buf[32];
  static byte idx = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (idx > 0) {
        buf[idx] = '\0';
        handleLine(buf);
        idx = 0;
      }
    } else if (idx < sizeof(buf) - 1) {
      buf[idx++] = c;
    }
  }
}
