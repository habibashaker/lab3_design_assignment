
#include <Arduino.h>
#include <ESP32Servo.h>

Servo servo1;
Servo servo2;

constexpr int SERVO1_PIN = 18;
constexpr int SERVO2_PIN = 19;
constexpr long BAUD_RATE = 115200;

String lineBuffer = "";

int clampAngle(int deg) {
  if (deg < 0) return 0;
  if (deg > 180) return 180;
  return deg;
}

void handleCommandLine(const String &rawLine) {
  String line = rawLine;
  line.trim();
  if (line.length() == 0) {
    return;
  }

  int commaIdx = line.indexOf(',');
  if (commaIdx < 0) {
    return;
  }

  String s1 = line.substring(0, commaIdx);
  String s2 = line.substring(commaIdx + 1);
  s1.trim();
  s2.trim();

  if (s1.length() == 0 || s2.length() == 0) {
    return;
  }

  int angle1 = clampAngle(s1.toInt());
  int angle2 = clampAngle(s2.toInt());

  servo1.write(angle1);
  servo2.write(angle2);

  Serial.print("ACK: ");
  Serial.print(angle1);
  Serial.print(",");
  Serial.println(angle2);
}

void setup() {
  Serial.begin(BAUD_RATE);
  delay(1000);

  servo1.attach(SERVO1_PIN, 500, 2400);
  servo2.attach(SERVO2_PIN, 500, 2400);

  servo1.write(90);
  servo2.write(90);
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      handleCommandLine(lineBuffer);
      lineBuffer = "";
    } else if (c != '\r') {
      lineBuffer += c;
      if (lineBuffer.length() > 64) {
        lineBuffer = "";
      }
    }
  }
}