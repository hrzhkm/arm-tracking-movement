#include <ESP32Servo.h>
#include <math.h>
#include <stdlib.h>

const int PAN_PIN  = 14;
const int TILT_PIN = 15;

const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2400;
const int SERVO_FREQUENCY_HZ = 50;

const int PAN_MIN_DEG  = 10;
const int PAN_MAX_DEG  = 170;
const int TILT_MIN_DEG = 35;
const int TILT_MAX_DEG = 135;

const unsigned long TIMEOUT_MS = 3000;
const unsigned long VELOCITY_TIMEOUT_MS = 120;
const unsigned long MOTION_INTERVAL_MS = 1000 / SERVO_FREQUENCY_HZ;

const float MAX_VELOCITY_DEG_S = 60.0f;
const float MAX_TRACKING_VELOCITY_DEG_S = 60.0f;
const float MAX_ACCELERATION_DEG_S2 = 180.0f;
const float POSITION_EPSILON_DEG = 0.01f;
const float MAX_RELATIVE_STEP_DEG = 3.0f;
const float MAX_TRACKING_LEAD_DEG = 1.0f;

Servo panServo;
Servo tiltServo;

unsigned long lastMsg = 0;
unsigned long lastMotionUpdate = 0;
bool holding = false;
bool motionInitialized = false;
bool velocityMode = false;
String buf;

struct AxisMotion {
  float position;
  float target;
  float velocity;
  float commandedVelocity;
  float minimum;
  float maximum;
};

AxisMotion panMotion = {
  90.0f,
  90.0f,
  0.0f,
  0.0f,
  PAN_MIN_DEG,
  PAN_MAX_DEG
};

AxisMotion tiltMotion = {
  90.0f,
  90.0f,
  0.0f,
  0.0f,
  TILT_MIN_DEG,
  TILT_MAX_DEG
};

float moveToward(float current, float target, float maximumDelta) {
  if (current < target) {
    return min(current + maximumDelta, target);
  }

  return max(current - maximumDelta, target);
}

int angleToMicroseconds(float angle) {
  float pulseWidth = SERVO_MIN_US
    + (angle / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
  return static_cast<int>(roundf(pulseWidth));
}

void writeServoPositions() {
  panServo.writeMicroseconds(angleToMicroseconds(panMotion.position));
  tiltServo.writeMicroseconds(angleToMicroseconds(tiltMotion.position));
}

void releaseServos() {
  if (panServo.attached()) {
    panServo.release();
  }

  if (tiltServo.attached()) {
    tiltServo.release();
  }

  panMotion.target = panMotion.position;
  panMotion.velocity = 0.0f;
  panMotion.commandedVelocity = 0.0f;
  tiltMotion.target = tiltMotion.position;
  tiltMotion.velocity = 0.0f;
  tiltMotion.commandedVelocity = 0.0f;
  velocityMode = false;
  holding = false;
}

void attachServos() {
  if (!panServo.attached()) {
    panServo.setPeriodHertz(SERVO_FREQUENCY_HZ);
    panServo.attach(PAN_PIN, SERVO_MIN_US, SERVO_MAX_US);
  }

  if (!tiltServo.attached()) {
    tiltServo.setPeriodHertz(SERVO_FREQUENCY_HZ);
    tiltServo.attach(TILT_PIN, SERVO_MIN_US, SERVO_MAX_US);
  }

  holding = true;
}

bool parseAngle(const String &value, float &angle) {
  if (value.length() == 0) {
    return false;
  }

  char *end = nullptr;
  angle = strtof(value.c_str(), &end);

  if (end == value.c_str() || *end != '\0') {
    return false;
  }

  return isfinite(angle);
}

void setRelativeTarget(AxisMotion &axis, float delta) {
  delta = constrain(
    delta,
    -MAX_RELATIVE_STEP_DEG,
    MAX_RELATIVE_STEP_DEG
  );

  bool reversing = (
    delta > 0.0f && axis.velocity < 0.0f
  ) || (
    delta < 0.0f && axis.velocity > 0.0f
  );

  if (delta == 0.0f || reversing) {
    axis.velocity = 0.0f;
    axis.target = axis.position;
  }

  axis.target = constrain(
    constrain(
      axis.target + delta,
      axis.position - MAX_TRACKING_LEAD_DEG,
      axis.position + MAX_TRACKING_LEAD_DEG
    ),
    axis.minimum,
    axis.maximum
  );
}

void setVelocityTarget(AxisMotion &axis, float velocity) {
  velocity = constrain(
    velocity,
    -MAX_TRACKING_VELOCITY_DEG_S,
    MAX_TRACKING_VELOCITY_DEG_S
  );

  bool reversing = (
    velocity > 0.0f && axis.velocity < 0.0f
  ) || (
    velocity < 0.0f && axis.velocity > 0.0f
  );

  if (velocity == 0.0f || reversing) {
    axis.velocity = 0.0f;
  }

  axis.commandedVelocity = velocity;
}

void updateAxis(AxisMotion &axis, float dt) {
  float distance = axis.target - axis.position;

  if (
    fabsf(distance) <= POSITION_EPSILON_DEG
    && fabsf(axis.velocity) <= MAX_ACCELERATION_DEG_S2 * dt
  ) {
    axis.position = axis.target;
    axis.velocity = 0.0f;
    return;
  }

  float accelerationStep = MAX_ACCELERATION_DEG_S2 * dt;
  float stoppingSpeed = sqrtf(
    accelerationStep * accelerationStep
    + 2.0f * MAX_ACCELERATION_DEG_S2 * fabsf(distance)
  ) - accelerationStep;
  float desiredSpeed = min(MAX_VELOCITY_DEG_S, stoppingSpeed);
  float desiredVelocity = distance < 0.0f ? -desiredSpeed : desiredSpeed;

  axis.velocity = moveToward(
    axis.velocity,
    desiredVelocity,
    accelerationStep
  );

  float nextPosition = axis.position + axis.velocity * dt;
  bool crossedTarget = (
    distance >= 0.0f
    && axis.velocity > 0.0f
    && nextPosition >= axis.target
  ) || (
    distance <= 0.0f
    && axis.velocity < 0.0f
    && nextPosition <= axis.target
  );

  if (crossedTarget) {
    axis.position = axis.target;
    axis.velocity = 0.0f;
    return;
  }

  float constrainedPosition = constrain(
    nextPosition,
    axis.minimum,
    axis.maximum
  );

  if (constrainedPosition != nextPosition) {
    axis.position = constrainedPosition;
    axis.velocity = 0.0f;
  } else {
    axis.position = nextPosition;
  }
}

void updateVelocityAxis(AxisMotion &axis, float dt) {
  axis.velocity = moveToward(
    axis.velocity,
    axis.commandedVelocity,
    MAX_ACCELERATION_DEG_S2 * dt
  );

  float nextPosition = axis.position + axis.velocity * dt;
  float constrainedPosition = constrain(
    nextPosition,
    axis.minimum,
    axis.maximum
  );

  axis.position = constrainedPosition;
  axis.target = constrainedPosition;
  if (constrainedPosition != nextPosition) {
    axis.velocity = 0.0f;
    axis.commandedVelocity = 0.0f;
  }
}

bool isMotionActive() {
  if (velocityMode) {
    return (
      fabsf(panMotion.commandedVelocity) > POSITION_EPSILON_DEG
      || fabsf(panMotion.velocity) > POSITION_EPSILON_DEG
      || fabsf(tiltMotion.commandedVelocity) > POSITION_EPSILON_DEG
      || fabsf(tiltMotion.velocity) > POSITION_EPSILON_DEG
    );
  }

  return (
    fabsf(panMotion.target - panMotion.position) > POSITION_EPSILON_DEG
    || fabsf(panMotion.velocity) > POSITION_EPSILON_DEG
    || fabsf(tiltMotion.target - tiltMotion.position) > POSITION_EPSILON_DEG
    || fabsf(tiltMotion.velocity) > POSITION_EPSILON_DEG
  );
}

void updateMotion() {
  if (!holding || !motionInitialized) {
    return;
  }

  unsigned long now = millis();
  unsigned long elapsed = now - lastMotionUpdate;

  if (elapsed < MOTION_INTERVAL_MS) {
    return;
  }

  lastMotionUpdate = now;
  float dt = min(elapsed / 1000.0f, 0.1f);

  if (velocityMode) {
    updateVelocityAxis(panMotion, dt);
    updateVelocityAxis(tiltMotion, dt);
  } else {
    updateAxis(panMotion, dt);
    updateAxis(tiltMotion, dt);
  }
  writeServoPositions();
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

  bool relative = line.length() > 2
    && (line[0] == 'R' || line[0] == 'r')
    && line[1] == ',';
  bool velocity = line.length() > 2
    && (line[0] == 'V' || line[0] == 'v')
    && line[1] == ',';

  if (relative || velocity) {
    line = line.substring(2);
  }

  int comma = line.indexOf(',');

  if (
    comma <= 0
    || comma >= line.length() - 1
    || line.indexOf(',', comma + 1) >= 0
  ) {
    Serial.print("Invalid command: ");
    Serial.println(line);
    return;
  }

  String panString = line.substring(0, comma);
  String tiltString = line.substring(comma + 1);

  panString.trim();
  tiltString.trim();

  float panValue;
  float tiltValue;

  if (
    !parseAngle(panString, panValue)
    || !parseAngle(tiltString, tiltValue)
  ) {
    Serial.print("Invalid angles: ");
    Serial.println(line);
    return;
  }

  if ((relative || velocity) && !motionInitialized) {
    Serial.println("Motion command requires an absolute position first");
    return;
  }

  if (velocity) {
    velocityMode = true;
    setVelocityTarget(panMotion, panValue);
    setVelocityTarget(tiltMotion, tiltValue);
  } else if (relative) {
    velocityMode = false;
    panMotion.commandedVelocity = 0.0f;
    tiltMotion.commandedVelocity = 0.0f;
    setRelativeTarget(panMotion, panValue);
    setRelativeTarget(tiltMotion, tiltValue);
  } else {
    velocityMode = false;
    panMotion.commandedVelocity = 0.0f;
    tiltMotion.commandedVelocity = 0.0f;
    panValue = constrain(panValue, panMotion.minimum, panMotion.maximum);
    tiltValue = constrain(tiltValue, tiltMotion.minimum, tiltMotion.maximum);
    panMotion.target = panValue;
    tiltMotion.target = tiltValue;
  }

  if (!motionInitialized) {
    panMotion.position = panValue;
    tiltMotion.position = tiltValue;
    motionInitialized = true;
  }

  bool wasHolding = holding;
  attachServos();
  writeServoPositions();
  lastMsg = millis();
  if (!wasHolding) {
    lastMotionUpdate = lastMsg;
  }

  Serial.print(
    velocity ? "Pan velocity: " : relative ? "Relative pan: " : "Pan: "
  );
  Serial.print(panValue, 2);
  Serial.print(
    velocity ? " Tilt velocity: " : relative ? " Relative tilt: " : " Tilt: "
  );
  Serial.println(tiltValue, 2);
}

void setup() {
  Serial.begin(115200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);

  Serial.println("Bird tracker ready");
  Serial.println("Absolute: pan,tilt");
  Serial.println("Velocity tracking: V,pan_deg_s,tilt_deg_s");
  Serial.println("Relative tracking: R,pan_delta,tilt_delta");
  Serial.println("Example: 90.00,90.00");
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

  if (
    holding
    && velocityMode
    && millis() - lastMsg > VELOCITY_TIMEOUT_MS
  ) {
    panMotion.commandedVelocity = 0.0f;
    tiltMotion.commandedVelocity = 0.0f;
  }

  updateMotion();

  if (
    holding
    && millis() - lastMsg > TIMEOUT_MS
    && !isMotionActive()
  ) {
    releaseServos();
  }
}
