#ifndef Actuator_h
#define Actuator_h

#include <Arduino.h>

struct MotionProfile {
  float maxSpeed;
  float acceleration;
  float deceleration;
};

struct PIDData {
  float output;
  float error;
  float integral;
};


struct ActuatorPinout {
  const int RPWM;
  const int LPWM;
  const int R_EN;
  const int L_EN;
  const int feedbackPin;
  };


PIDData PID(float setpoint, float currentVal, float prevError,
            float integral, float Kp, float Ki, float Kd,
            unsigned long time0, unsigned long time1);

class Actuator {
  private:
  const ActuatorPinout actuatorPinout;

  float Kp = 0.00;
  float Ki = 0.00;
  float Kd = 0.00;

  //PID stuff trust this helps performance
  float setpoint = 0.0f;
  float currentVal = 0.0f;
  float prevError = 0.0f;
  float integral = 0.0f;
  unsigned long time0 = 0;
  unsigned long time1 = 0;

  PIDData PIDOutput = {0.0f, 0.0f, 0.0f};


  MotionProfile motionProfile = {0.0f, 0.0f, 0.0f};

  public:
    Actuator(ActuatorPinout actuator);
    Actuator(ActuatorPinout actuator, float Kp, float Ki, float Kd);
    Actuator(ActuatorPinout actuator, float Kp, float Ki, float Kd, MotionProfile motionProfile);


  void turnOn();

  void turnOff();

  void initPinmode();

  void displayPinout();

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

  void setPIDGains(float Kp, float Ki, float Kd);

  void setTime0(unsigned long time0);

  void setSetpoint(float setpoint);

  void setPIDState(float currentVal, float prevError, float integral,
                  unsigned long time1);

  void PIDInput();

  void PIDInput(float setpoint, float currentVal, float prevError,
                float integral, float Kp, float Ki, float Kd,
                unsigned long time0, unsigned long time1);

  void setPIDOutput(PIDData output);

  PIDData getPIDState();

  //TODO this probably wasn't tested when created, ensure Extend and Retract physically do what they say
  void driveExtend(int speed);

  void driveRetract(int speed);

  void stopActuator();
};

// ---------- PID Controller Functions ----------


PIDData PID(float setpoint, float currentVal, float prevError, float integral,
            float Kp, float Ki, float Kd, unsigned long time0, unsigned long time1);

// -------- Converting to Angle Stuff -----------

float rawToPitchDeg(int raw);


extern const float DEAD_BAND;
extern const float integralCeiling;
extern const float integralFloor;
extern const int RETRACTED_RAW;
extern const int EXTENDED_RAW;
extern const int NEUTRAL_RAW;
extern const float ACTUATOR_STROKE_IN;
extern const float A;
extern const float B;
extern const float C;
extern const float D;
extern const float E;
extern const float F;
extern float neutralLinkageLength;

float wantedPitchToPID(Actuator &actuator, float wantedPitchDeg, unsigned long lastControlTime);
float wantedPitchToPID(Actuator &actuator, float wantedPitchDeg,
                       unsigned long lastControlTime, unsigned long now);

#endif
