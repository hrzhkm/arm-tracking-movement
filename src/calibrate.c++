// platformio run -e calibrate -t upload
#include <ESP32Servo.h>
#include <stdlib.h>

const int PAN_PIN = 14;
const int TILT_PIN = 15;

const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2400;
const int SERVO_FREQUENCY_HZ = 100;

Servo panServo;
Servo tiltServo;
String buf;

void releaseServos() {
  panServo.release();
  tiltServo.release();
}

int angleToMicroseconds(int angle) {
  return SERVO_MIN_US
    + angle * (SERVO_MAX_US - SERVO_MIN_US) / 180;
}

void handleLine(String line) {
  line.trim();
  line.toUpperCase();

  if (line == "D") {
    releaseServos();
    Serial.println("Servos released");
    return;
  }

  if (
    line.length() < 3
    || line[1] != ','
    || (line[0] != 'P' && line[0] != 'T')
  ) {
    Serial.println("Invalid command");
    return;
  }

  char *end = nullptr;
  long requestedAngle = strtol(line.c_str() + 2, &end, 10);
  if (end == line.c_str() + 2 || *end != '\0') {
    Serial.println("Invalid angle");
    return;
  }

  bool isPan = line[0] == 'P';
  Servo &servo = isPan ? panServo : tiltServo;
  int angle = constrain(requestedAngle, 0, 180);

  releaseServos();
  if (!servo.attached()) {
    servo.setPeriodHertz(SERVO_FREQUENCY_HZ);
    servo.attach(
      isPan ? PAN_PIN : TILT_PIN,
      SERVO_MIN_US,
      SERVO_MAX_US
    );
  }
  servo.writeMicroseconds(angleToMicroseconds(angle));

  Serial.print(isPan ? "Pan: " : "Tilt: ");
  Serial.print(angle);
  Serial.print(" deg, ");
  Serial.print(angleToMicroseconds(angle));
  Serial.println(" us");
}

void setup() {
  Serial.begin(115200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);

  Serial.println("Pan/tilt calibration ready");
  Serial.println("P,0..180  T,0..180  D=release");
  Serial.println("Start near center: P,90 then T,90");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (buf.length() > 0) {
        handleLine(buf);
        buf = "";
      }
    } else if (buf.length() < 16) {
      buf += c;
    } else {
      buf = "";
    }
  }
}
