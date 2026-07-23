#include <ESP32Servo.h>

const int PAN_PIN  = 14;
const int TILT_PIN = 15;

const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2400;

const int PAN_MIN_DEG  = 10;
const int PAN_MAX_DEG  = 170;
const int TILT_MIN_DEG = 20;
const int TILT_MAX_DEG = 120;

const unsigned long TIMEOUT_MS = 3000;

Servo panServo;
Servo tiltServo;

unsigned long lastMsg = 0;
bool holding = false;
String buf;

void releaseServos() {
  if (panServo.attached()) {
    panServo.release();
  }

  if (tiltServo.attached()) {
    tiltServo.release();
  }

  holding = false;
}

void attachServos() {
  if (!panServo.attached()) {
    panServo.setPeriodHertz(50);
    panServo.attach(PAN_PIN, SERVO_MIN_US, SERVO_MAX_US);
  }

  if (!tiltServo.attached()) {
    tiltServo.setPeriodHertz(50);
    tiltServo.attach(TILT_PIN, SERVO_MIN_US, SERVO_MAX_US);
  }

  holding = true;
}

bool isNumber(const String &value) {
  if (value.length() == 0) {
    return false;
  }

  for (unsigned int i = 0; i < value.length(); i++) {
    if (!isDigit(value[i])) {
      return false;
    }
  }

  return true;
}

void handleLine(String line) {
  line.trim();

  if (line.length() == 0) {
    return;
  }

  if (line.equalsIgnoreCase("D")) {
    releaseServos();
    Serial.println("Servos released");
    return;
  }

  int comma = line.indexOf(',');

  if (comma <= 0 || comma >= line.length() - 1) {
    Serial.print("Invalid command: ");
    Serial.println(line);
    return;
  }

  String panString = line.substring(0, comma);
  String tiltString = line.substring(comma + 1);

  panString.trim();
  tiltString.trim();

  if (!isNumber(panString) || !isNumber(tiltString)) {
    Serial.print("Invalid angles: ");
    Serial.println(line);
    return;
  }

  int panAngle = constrain(
    panString.toInt(),
    PAN_MIN_DEG,
    PAN_MAX_DEG
  );

  int tiltAngle = constrain(
    tiltString.toInt(),
    TILT_MIN_DEG,
    TILT_MAX_DEG
  );

  attachServos();

  panServo.write(panAngle);
  tiltServo.write(tiltAngle);

  lastMsg = millis();

  Serial.print("Pan: ");
  Serial.print(panAngle);
  Serial.print(" Tilt: ");
  Serial.println(tiltAngle);
}

void setup() {
  Serial.begin(115200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);

  Serial.println("Bird tracker ready");
  Serial.println("Protocol: pan,tilt");
  Serial.println("Example: 90,90");
  Serial.println("Release: D");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (buf.length() > 0) {
        handleLine(buf);
        buf = "";
      }
    } else if (buf.length() < 32) {
      buf += c;
    } else {
      buf = "";
    }
  }

  if (holding && millis() - lastMsg > TIMEOUT_MS) {
    releaseServos();
  }
}
