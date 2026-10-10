#include "Actuator.h"

// Actuator Wrapper Class

PIDData PID(float setpoint, float currentVal, float prevError,
            float integral, float Kp, float Ki, float Kd,
            unsigned long time0, unsigned long time1);

    Actuator::Actuator(ActuatorPinout actuator) : actuatorPinout(actuator) {}

    Actuator::Actuator(ActuatorPinout actuator, float Kp, float Ki, float Kd)
              : actuatorPinout(actuator), Kp(Kp), Ki(Ki), Kd(Kd) {}

    Actuator::Actuator(ActuatorPinout actuator, float Kp, float Ki, float Kd, MotionProfile motionProfile)
              : actuatorPinout(actuator), Kp(Kp), Ki(Ki), Kd(Kd), motionProfile(motionProfile) {}

  void Actuator::turnOn() {
    pinMode(actuatorPinout.RPWM, OUTPUT);
    pinMode(actuatorPinout.LPWM, OUTPUT);
    pinMode(actuatorPinout.R_EN, OUTPUT);
    pinMode(actuatorPinout.L_EN, OUTPUT);
    pinMode(actuatorPinout.feedbackPin, INPUT);
    stopActuator();
  }

  void Actuator::turnOff() {
    digitalWrite(actuatorPinout.R_EN, LOW);
    digitalWrite(actuatorPinout.L_EN, LOW);
    stopActuator();
  }

  void Actuator::initPinmode() {
    stopActuator();
    digitalWrite(actuatorPinout.R_EN, HIGH);
    digitalWrite(actuatorPinout.L_EN, HIGH);
  }

  void Actuator::displayPinout() { // Don't spam call this it slows down the arduino like crazy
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





  void Actuator::setPIDGains(float Kp, float Ki, float Kd) {
    this->Kp = Kp;
    this->Ki = Ki;
    this->Kd = Kd;
  }

  void Actuator::setTime0(unsigned long time0) {
    this->time0 = time0;
  }

  void Actuator::setSetpoint(float setpoint) {
    this->setpoint = setpoint;
  }

  void Actuator::setPIDState(float currentVal, float prevError, float integral, unsigned long time1) {
    this->currentVal = currentVal;
    this->prevError = prevError;
    this->integral = integral;
    this->time1 = time1;
  }

  void Actuator::PIDInput() {
    PIDOutput = PID(setpoint, currentVal, prevError, integral, Kp, Ki, Kd, time0, time1);
  }
  void Actuator::PIDInput(float setpoint, float currentVal, float prevError, float integral, float Kp, float Ki, float Kd, unsigned long time0, unsigned long time1) {
    PIDOutput = PID(setpoint, currentVal, prevError, integral, Kp, Ki, Kd, time0, time1);
  }

  void Actuator::setPIDOutput(PIDData output) {
    PIDOutput = output;
  }

  PIDData Actuator::getPIDState() {
    return PIDOutput;
  }

  //TODO this probably wasn't tested when created, ensure Extend and Retract physically do what they say
  void Actuator::driveExtend(int speed) {
    // swap with driveRetract if this actually retracts ds instead of extends
    analogWrite(actuatorPinout.RPWM, 0);
    analogWrite(actuatorPinout.LPWM, constrain(speed, 0, 255));
  }

  void Actuator::driveRetract(int speed) {
    // swap with driveExtend if this actually extends instead of retracts
    analogWrite(actuatorPinout.LPWM, 0);
    analogWrite(actuatorPinout.RPWM, constrain(speed, 0, 255));
  }

  void Actuator::stopActuator() {
    analogWrite(actuatorPinout.RPWM, 0);
    analogWrite(actuatorPinout.LPWM, 0);
  }

// ---------- PID Controller Functions ----------
/*
float TrapezoidalMotionProfile(float setpoint, float currentVal,
                              MotionProfile motionProfile, unsigned long time0,
                              unsigned long time1) {

  float dt = float(time1) - float(time0);

  float newSetpoint;
  float vMax;

  float dc = 0;
  float tc = 0;

  float ta = motionProfile.maxSpeed / motionProfile.acceleration;
  float da = .5 * ta * motionProfile.acceleration;

  float tda = motionProfile.maxSpeed / motionProfile.deceleration;
  float dda = .5 * tda * motionProfile.deceleration;

  float dTotal = setpoint - currentVal;

  if (dTotal <= da + dda) {
    vMax = sqrt(dTotal * motionProfile.acceleration);
  } else {
    dc = dTotal - (da + dda);
    tc = dc / motionProfile.maxSpeed;
  }

  float tt = ta + tda + tc;

  if (dt <= ta) {
    newSetpoint = 0.5 * motionProfile.acceleration * dt * dt;
  } else if (ta <= dt && dt <= ta + tc) {
    newSetpoint = da + motionProfile.maxSpeed * (dt - ta);
  } else if (ta + tc <= dt && dt <= tt) {
    newSetpoint = dt - (.5 * motionProfile.acceleration) * (tt - dt) * (tt - dt);
  }


  return newSetpoint;
}
*/

PIDData PID(float setpoint, float currentVal, float prevError, float integral,
            float Kp, float Ki, float Kd, unsigned long time0, unsigned long time1) {
    unsigned long elapsedMs = time1 - time0;
    float dt = (elapsedMs) / 1000.0f; // must be in seconds

    float error = setpoint - currentVal;
    integral = constrain(integral, integralFloor, integralCeiling);
    if (elapsedMs == 0) {
       float output = (error * Kp) + (integral * Ki);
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

// -------- Converting to Angle Stuff -----------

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


float wantedPitchToPID(Actuator &actuator, float wantedPitchDeg, unsigned long lastControlTime) {
    return wantedPitchToPID(actuator, wantedPitchDeg, lastControlTime, millis());
}

float wantedPitchToPID(Actuator &actuator, float wantedPitchDeg,
                       unsigned long lastControlTime, unsigned long now) {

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
