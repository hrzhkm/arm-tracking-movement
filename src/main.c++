
#include <ESP32Servo.h>

const int PAN_PIN  = 14;
const int TILT_PIN = 15;
// ---------------------------------------------------------------------------

const int SERVO_MIN_US = 500;   
const int SERVO_MAX_US = 2400;

// Mechanical limits in degrees. Adjust these four values for your mount.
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
  panServo.release();
  tiltServo.release();
  holding = false;
}

void attachServo(Servo &servo, int pin) {
  releaseServos();
  if (!servo.attached()) {
    servo.setPeriodHertz(50);
    servo.attach(pin, SERVO_MIN_US, SERVO_MAX_US);
  }
  holding = true;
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
  line.toUpperCase();
  if (line.length() == 0) return;

  if (line == "D") {
    releaseServos();
    Serial.println("Servos released (signal held LOW)");
    return;
  }

  int comma = line.indexOf(',');
  if (comma != 1 || (line[0] != 'P' && line[0] != 'T')) return;

  char axis = line[0];
  String angleStr = line.substring(comma + 1);
  if (!isNumber(angleStr)) return;

  Servo &servo = axis == 'P' ? panServo : tiltServo;
  int pin = axis == 'P' ? PAN_PIN : TILT_PIN;
  int minDeg = axis == 'P' ? PAN_MIN_DEG : TILT_MIN_DEG;
  int maxDeg = axis == 'P' ? PAN_MAX_DEG : TILT_MAX_DEG;
  int angle = constrain(angleStr.toInt(), minDeg, maxDeg);

  attachServo(servo, pin);
  servo.write(angle);
  lastMsg = millis();

  Serial.print(axis == 'P' ? "Pan: " : "Tilt: ");
  Serial.print(angle);
  Serial.println(" deg (other servo released)");
}

void setup() {
  Serial.begin(115200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  Serial.println("One-axis servo calibration (no servo moves at startup)");
  Serial.println("Pan: P,angle  Tilt: T,angle  Release: D");
  Serial.println("Examples: P,90  P,0  P,180  T,90  T,0  T,180");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (buf.length() > 0) handleLine(buf);
      buf = "";
    } else {
      buf += c;
    }
  }

  if (holding && millis() - lastMsg > TIMEOUT_MS) {
    releaseServos();
  }
}
