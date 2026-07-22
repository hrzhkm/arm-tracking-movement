
#include <ESP32Servo.h>

const int PAN_PIN  = 14;
const int TILT_PIN = 15;
// ---------------------------------------------------------------------------

const int SERVO_MIN_US = 500;   
const int SERVO_MAX_US = 2400;
const unsigned long TIMEOUT_MS = 3000;

Servo panServo;
Servo tiltServo;
unsigned long lastMsg = 0;
bool attached = false;
String buf;

void attachServos() {
  panServo.setPeriodHertz(50);
  tiltServo.setPeriodHertz(50);
  panServo.attach(PAN_PIN, SERVO_MIN_US, SERVO_MAX_US);
  tiltServo.attach(TILT_PIN, SERVO_MIN_US, SERVO_MAX_US);
  attached = true;
}

void detachServos() {
  panServo.detach();
  tiltServo.detach();
  attached = false;
}

bool isNumber(const String &s) {
  if (s.length() == 0) return false;
  for (unsigned int i = 0; i < s.length(); i++) {
    if (!isDigit(s[i])) return false;
  }
  return true;
}

void handleLine(String line) {
  line.trim();
  if (line.length() == 0) return;

  if (line == "D") {
    detachServos();
    return;
  }

  int comma = line.indexOf(',');
  if (comma < 0) return;

  String panStr = line.substring(0, comma);
  String tiltStr = line.substring(comma + 1);
  if (!isNumber(panStr) || !isNumber(tiltStr)) return;   // ignore garbage

  int pan = constrain(panStr.toInt(), 0, 180);
  int tilt = constrain(tiltStr.toInt(), 0, 180);

  if (!attached) attachServos();
  panServo.write(pan);
  tiltServo.write(tilt);
  lastMsg = millis();
}

void setup() {
  Serial.begin(115200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  attachServos();
  panServo.write(90);    // centre
  tiltServo.write(90);
  lastMsg = millis();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      handleLine(buf);
      buf = "";
    } else if (c != '\r') {
      buf += c;
    }
  }

  if (attached && millis() - lastMsg > TIMEOUT_MS) {
    detachServos();
  }
}
