#include <math.h>

const float PITCH_DEG = 7.0;
const float CYCLE_SECONDS = 10.0;
const unsigned long CONTROL_INTERVAL_MS = 25;

const unsigned long PRINT_INTERVAL_MS = 100;

const float DEAD_BAND = 0.05f;
const int LARGE_ERROR = 50;
const int SLOW_SPEED = 100;
const int FAST_SPEED = 180;

struct PIDData {
  float output;
  float error;
  float integral;
};

PIDData PitchPIDOutput = {10.0f, 0.0f, 0.0f};
PIDData YawPIDOutput = {10.0f, 0.0f, 0.0f};

struct Gains {
  float Kp;
  float Ki;
  float Kd;
};

Gains pitchActuatorGains = {20.00f, 0.00f, 0.00f};
Gains yawActuatorGains = {20.00f, 0.00f, 0.00f};

const float integralCeiling = 1000000;
const float integralFloor = -1000000;

const float C = 13.747;
const float A = 3.525;
const float B = 13.288;
const float D = 12.852;
const float E = 5.788;
const float F = 11.475;

struct ActuatorPinout {
  const int RPWM;
  const int LPWM;
  const int R_EN;
  const int L_EN;
  const int feedbackPin;
  };

const ActuatorPinout pitchActuatorPinout = {10, 11, 12, 13, A3};
const ActuatorPinout yawActuatorPinout = {6, 5, 4, 3, A1};

const int RETRACTED_RAW = 1021;
const int EXTENDED_RAW  = 196;

const int NEUTRAL_RAW = 600;

const float ACTUATOR_STROKE_IN = 4.0;

float neutralLinkageLength;
float actuatorTravelForPitch;

unsigned long lastControlTime = 0;
unsigned long printControlTime = 0;
unsigned long cycleTimeMs = 0;

PIDData PID(float setpoint, float currentVal, float prevError,
            float integral, float Kp, float Ki, float Kd,
            unsigned long time0, unsigned long time1);

class Actuator {
  private:
  const ActuatorPinout actuatorPinout;

  float Kp = 0.00;
  float Ki = 0.00;
  float Kd = 0.00;

  float setpoint = 0.0f;
  float currentVal = 0.0f;
  float prevError = 0.0f;
  float integral = 0.0f;
  unsigned long time0 = 0;
  unsigned long time1 = 0;

  PIDData PIDOutput = {0.0f, 0.0f, 0.0f};

  public:
    Actuator(ActuatorPinout actuator) : actuatorPinout(actuator) {}
    Actuator(ActuatorPinout actuator, float Kp, float Ki, float Kd) : actuatorPinout(actuator), Kp(Kp), Ki(Ki), Kd(Kd) {}

  void turnOn() {
    pinMode(actuatorPinout.RPWM, OUTPUT);
    pinMode(actuatorPinout.LPWM, OUTPUT);
    pinMode(actuatorPinout.R_EN, OUTPUT);
    pinMode(actuatorPinout.L_EN, OUTPUT);
    pinMode(actuatorPinout.feedbackPin, INPUT);
    stopActuator();
  }

  void turnOff() {
      digitalWrite(actuatorPinout.R_EN, LOW);
      digitalWrite(actuatorPinout.L_EN, LOW);
      stopActuator();
    }

  void initPinmode() {
    stopActuator();
    digitalWrite(actuatorPinout.R_EN, HIGH);
    digitalWrite(actuatorPinout.L_EN, HIGH);
  }

  void displayPinout() {
      Serial.print("RPWM: ");
      Serial.print(actuatorPinout.RPWM);
      Serial.print(" LPWM: ");
      Serial.print(actuatorPinout.LPWM);
      Serial.print(" R_EN: ");
      Serial.print(actuatorPinout.R_EN);
      Serial.print(" L_EN: ");
      Serial.print(actuatorPinout.L_EN);
      Serial.print(" feedbackPin: ");
      Serial.println(actuatorPinout.feedbackPin);

    }

  ActuatorPinout getActuatorPinout() {
    return actuatorPinout;
  }

  int getFeedbackPin() {
    return actuatorPinout.feedbackPin;
  }

  int getFeedbackValue() {
    return analogRead(actuatorPinout.feedbackPin);
  }

  PIDData getPIDOutput() {
    return PIDOutput;
  }

  void setPIDGains(float Kp, float Ki, float Kd) {
    this->Kp = Kp;
    this->Ki = Ki;
    this->Kd = Kd;
  }

  void setTime0(unsigned long time0) {
    this->time0 = time0;
  }

  void setSetpoint(float setpoint) {
    this->setpoint = setpoint;
  }

  void setPIDState(float currentVal, float prevError, float integral, unsigned long time1) {
    this->currentVal = currentVal;
    this->prevError = prevError;
    this->integral = integral;
    this->time1 = time1;
  }

  void PIDInput() {
    PIDOutput = PID(setpoint, currentVal, prevError, integral, Kp, Ki, Kd, time0, time1);
  }
  void PIDInput(float setpoint, float currentVal, float prevError, float integral, float Kp, float Ki, float Kd, unsigned long time0, unsigned long time1) {
    PIDOutput = PID(setpoint, currentVal, prevError, integral, Kp, Ki, Kd, time0, time1);
  }

  void setPIDOutput(PIDData output) {
    PIDOutput = output;
  }

  PIDData getPIDState() {
    return PIDOutput;
  }

  void driveExtend(int speed) {

    analogWrite(actuatorPinout.RPWM, 0);
    analogWrite(actuatorPinout.LPWM, constrain(speed, 0, 255));
  }

  void driveRetract(int speed) {

    analogWrite(actuatorPinout.LPWM, 0);
    analogWrite(actuatorPinout.RPWM, constrain(speed, 0, 255));
  }

  void stopActuator() {
    analogWrite(actuatorPinout.RPWM, 0);
    analogWrite(actuatorPinout.LPWM, 0);
  }
 };

Actuator pitchActuator = Actuator(pitchActuatorPinout);
Actuator yawActuator = Actuator(yawActuatorPinout);

PIDData PID(float setpoint, float currentVal, float prevError, float integral, float Kp, float Ki, float Kd, unsigned long time0, unsigned long time1) {
    unsigned long elapsedMs = time1 - time0;
    float dt = (elapsedMs) / 1000.0f;

    float error = setpoint - currentVal;
    integral = constrain(integral, integralFloor, integralCeiling);

    if (fabs(error) <= DEAD_BAND) {
      return {0.0f, error, 0.0f};
    }

    if (elapsedMs == 0) {
      float output = error * Kp + integral * Ki;
      return {constrain(output, -255.0f, 255.0f), error, integral};
    }

    if (fabs(error) > DEAD_BAND) {
      integral += error * dt;
    }

    integral = constrain(integral, integralFloor, integralCeiling);

    float derivative = (error - prevError) / dt;

    float output = error * Kp + integral * Ki + derivative * Kd;

    return {-constrain(output, -255.0f, 255.0f), error, integral};

}

float rawToPitchDeg(int raw) {

    float rawPerInch =
        (float)(EXTENDED_RAW - RETRACTED_RAW)
        / ACTUATOR_STROKE_IN;

    float displacement =
        (raw - NEUTRAL_RAW) / rawPerInch;

    float actualLength =
        neutralLinkageLength + displacement;

    float G = atan(A / B);
    float H = atan(F / E);

    float thetaNeutral = PI - G - H;

    float cosTheta =
        (C*C + D*D - actualLength*actualLength)
        / (2.0f * C * D);

    cosTheta = constrain(cosTheta, -1.0f, 1.0f);

    float thetaActual = acos(cosTheta);

    return degrees(thetaNeutral - thetaActual);
}

float wantedPitchToPID(Actuator &actuator, float wantedPitchDeg, unsigned long now) {

    int raw = actuator.getFeedbackValue();

    float actualPitchDeg = rawToPitchDeg(raw);

    PIDData previous = actuator.getPIDOutput();

    actuator.setSetpoint(wantedPitchDeg);
    actuator.setTime0(lastControlTime);
    actuator.setPIDState(
        actualPitchDeg,
        previous.error,
        previous.integral,
        now
    );
    actuator.PIDInput();

    return actuator.getPIDOutput().output;
}

void setup() {
  Serial.begin(9600);

  pitchActuator.setPIDGains(
      pitchActuatorGains.Kp,
      pitchActuatorGains.Ki,
      pitchActuatorGains.Kd
  );
  yawActuator.setPIDGains(
      yawActuatorGains.Kp,
      yawActuatorGains.Ki,
      yawActuatorGains.Kd
  );

  pitchActuator.turnOn();
  yawActuator.turnOn();
  pitchActuator.initPinmode();
  yawActuator.initPinmode();

  float G = degrees(atan(A / B));
  float H = degrees(atan(F / E));

  float thetaNeutral = 180.0 - H - G;
  neutralLinkageLength = sqrt(
    C * C + D * D - 2.0 * C * D * cos(radians(thetaNeutral))
  );

  float thetaPitch = 180.0 - PITCH_DEG - H - G;
  float pitchLinkageLength = sqrt(
    C * C + D * D - 2.0 * C * D * cos(radians(thetaPitch))
  );

  actuatorTravelForPitch = pitchLinkageLength - neutralLinkageLength;

  Serial.println("Controller started.");
  Serial.print("Neutral linkage length: ");
  Serial.println(neutralLinkageLength);
  Serial.print("Travel for pitch, inches: ");
  Serial.println(actuatorTravelForPitch);
  Serial.println("Set NEUTRAL_RAW using the level-position feedback value.");

  Serial.print("Pitch Actuator Pinout: ");
  pitchActuator.displayPinout();
  Serial.print("Yaw Actuator Pinout: ");
  yawActuator.displayPinout();

  Serial.print("Pitch Actuator PID Gains: Kp=");
  Serial.print(pitchActuatorGains.Kp);
  Serial.print(" Ki=");
  Serial.print(pitchActuatorGains.Ki);
  Serial.print(" Kd=");
  Serial.println(pitchActuatorGains.Kd);

  Serial.print("Yaw Actuator PID Gains: Kp=");
  Serial.print(yawActuatorGains.Kp);
  Serial.print(" Ki=");
  Serial.print(yawActuatorGains.Ki);
  Serial.print(" Kd=");
  Serial.println(yawActuatorGains.Kd);

  Serial.println("Target, Actual, Error");

  lastControlTime = millis();
  printControlTime = millis();
}

void loop() {
  unsigned long now = millis();

  if (now - lastControlTime < CONTROL_INTERVAL_MS) {
    return;
  }

const unsigned long cycleDurationMs = (unsigned long)(CYCLE_SECONDS * 1000.0f);
cycleTimeMs = (cycleTimeMs + (now - lastControlTime) % cycleDurationMs) % cycleDurationMs;
float phase = 2.0f * PI * cycleTimeMs / cycleDurationMs;
float wantedPitchDeg = PITCH_DEG * cos(phase);
float wantedYawDeg = PITCH_DEG * sin(phase);

float motorOutput = wantedPitchToPID(pitchActuator, wantedPitchDeg, now);

float pitchErrorDeg = pitchActuator.getPIDOutput().error;

if (fabs(pitchErrorDeg) <= DEAD_BAND) {
    pitchActuator.stopActuator();
} else if (motorOutput > 0) {
    pitchActuator.driveRetract((int)motorOutput);
} else {
    pitchActuator.driveExtend((int)-motorOutput);
}

float yawMotorOutput = wantedPitchToPID(yawActuator, wantedYawDeg, now);
float yawErrorDeg = yawActuator.getPIDOutput().error;

if (fabs(yawErrorDeg) <= DEAD_BAND) {
    yawActuator.stopActuator();
} else if (yawMotorOutput > 0) {
    yawActuator.driveRetract((int)yawMotorOutput);
} else {
    yawActuator.driveExtend((int)-yawMotorOutput);
}

  Serial.println();
  Serial.println();
  Serial.println(yawMotorOutput);
  Serial.println();
  Serial.println();

  if (now - printControlTime >= PRINT_INTERVAL_MS) {
      Serial.print(wantedPitchDeg);
      Serial.print(", ");
      Serial.print(wantedPitchDeg - pitchErrorDeg);
      Serial.print(", ");
      Serial.println(pitchErrorDeg);
      Serial.print(wantedYawDeg);
      Serial.print(", ");
      Serial.print(wantedYawDeg - yawErrorDeg);
      Serial.print(", ");
      Serial.println(yawErrorDeg);

      Serial.println();
      Serial.println();

      printControlTime = now;
  }

  lastControlTime = now;

  }
