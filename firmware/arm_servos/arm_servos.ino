// Serial protocol at 115200 baud, one command per line:
//   A,j1,j2,j3,j4,ms   arm angles in degrees (0-180), move time in ms
//   G,angle,ms         gripper angle in degrees, move time in ms
#ifdef ESP32
#include <ESP32Servo.h>
const int PINS[5] = {13, 14, 27, 26, 25};
#else
#include <Servo.h>
const int PINS[5] = {3, 5, 6, 9, 10};
#endif

Servo servos[5];
float from[5], target[5], now_[5];
unsigned long began[5], length_[5];
char line[48];
int used = 0;

void moveTo(int i, int angle, long ms) {
  from[i] = now_[i];
  target[i] = constrain(angle, 0, 180);
  began[i] = millis();
  length_[i] = ms > 0 ? ms : 1;
}

void handle(const char *text) {
  int a, b, c, d;
  long ms;
  if (sscanf(text, "A,%d,%d,%d,%d,%ld", &a, &b, &c, &d, &ms) == 5) {
    moveTo(0, a, ms);
    moveTo(1, b, ms);
    moveTo(2, c, ms);
    moveTo(3, d, ms);
  } else if (sscanf(text, "G,%d,%ld", &a, &ms) == 2) {
    moveTo(4, a, ms);
  }
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 5; i++) {
    from[i] = target[i] = now_[i] = 90;
    length_[i] = 1;
    servos[i].attach(PINS[i]);
    servos[i].write(90);
  }
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') {
      line[used] = '\0';
      handle(line);
      used = 0;
    } else if (used < (int)sizeof(line) - 1) {
      line[used++] = ch;
    }
  }
  for (int i = 0; i < 5; i++) {
    float part = min(1.0f, (millis() - began[i]) / (float)length_[i]);
    now_[i] = from[i] + (target[i] - from[i]) * part;
    servos[i].write((int)(now_[i] + 0.5f));
  }
  delay(20);
}
