#include <Servo.h>

Servo servo1;
Servo servo2;

const int PIN_JOINT1 = 9;
const int PIN_JOINT2 = 10;

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  servo1.attach(PIN_JOINT1);
  servo2.attach(PIN_JOINT2);
  servo1.write(90);
  servo2.write(90);
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    int comma = line.indexOf(',');
    if (comma > 0) {
      int a1 = constrain(line.substring(0, comma).toInt(), 0, 180);
      int a2 = constrain(line.substring(comma + 1).toInt(), 0, 180);
      servo1.write(a1);
      servo2.write(a2);
      Serial.print("OK ");
      Serial.print(a1);
      Serial.print(",");
      Serial.println(a2);
    }
  }
}
