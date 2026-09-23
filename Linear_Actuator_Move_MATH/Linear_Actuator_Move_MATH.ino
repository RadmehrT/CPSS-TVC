#include <math.h>

// ---------- Motion settings ----------
const float PITCH_DEG = 7.0;
const float CYCLE_SECONDS = 10.0;  // One full sine-wave rotation
const unsigned long CONTROL_INTERVAL_MS = 25;

// ---------- Print settings ----------
const unsigned long PRINT_INTERVAL_MS = 100;

// ---------- Bang-bang controller ----------
const int DEAD_BAND = 5; // TODO: Tune this
const int LARGE_ERROR = 50;
const int SLOW_SPEED = 100;
const int FAST_SPEED = 180;

// ---------- PID controller ----------

struct PIDData {
  float output;
  float error;
  float integral;
};

PIDData PitchPIDOutput = {0.0f, 0.0f, 0.0f};
PIDData YawPIDOutput = {0.0f, 0.0f, 0.0f};

struct Gains {
  float Kp;
  float Ki;
  float Kd;
};

Gains pitchActuatorGains = {0.00, 0.00, 0.00}; //TODO tune, Should be identitcal to yaw but just in case
Gains yawActuatorGains = {0.00, 0.00, 0.00}; //TODO tune, Should be identitcal to yaw but just in case

const float integralCeiling = 0.00; //TODO: Tune
const float integralFloor = 0.00; //TODO: Tune

// ---------- Linkage dimensions ----------
const float C = 13.747;
const float A = 3.525;
const float B = 13.288;
const float D = 12.852;
const float E = 5.788;
const float F = 11.475;

// ---------- BTS7960 pins ----------
// Use PWM-capable pins for BOTH RPWM and LPWM.
// These pins work on Arduino Uno/Nano, but can be changed if needed

struct ActuatorPinout {
  const int RPWM;
  const int LPWM;
  const int R_EN;
  const int L_EN;
  const int feedbackPin;
  };

const ActuatorPinout pitchActuatorPinout = {10, 11, 12, 13, A3};
const ActuatorPinout yawActuatorPinout = {6, 5, 4, 3, A1};

Actuator pitchActuator;
Actuator yawActuator;

/*
 * legacy pinout setup:
const int RPWM1 = 10;
const int LPWM1 = 11;
const int R_EN1 = 12;
const int L_EN1 = 13;

const int RPWM2 = 6;
const int LPWM2 = 5;
const int R_EN2 = 4;
const int L_EN2 = 3;
*/

// ---------- Actuator feedback ---------- // now located in actuator pinout struct.
//const int feedbackPin = A3;

// Calibration values: confirm these with Serial Monitor.
const int RETRACTED_RAW = 1021;
const int EXTENDED_RAW  = 196;

// IMPORTANT:
// With the plate level and actuator at its neutral starting point,
// read analogRead(A3) and enter that number here.
const int NEUTRAL_RAW = 600;

// Actuator stroke in inches.
const float ACTUATOR_STROKE_IN = 4.0;

// ---------- Calculated linkage values ----------
float neutralLinkageLength;
float actuatorTravelForPitch;

unsigned long lastControlTime = 0;
unsigned long printControlTime = 0;


// Actuator Wrapper Class

class Actuator {
  private: 
  const ActuatorPinout actuatorPinout;
  
  float Kp = 0.00; // TODO: Tune
  float Ki = 0.00; // TODO: Tune
  float Kd = 0.00; // TODO: Tune

  //PID stuff trust this helps performance
  float setpoint;
  float currentVal;
  float prevError;
  float integral;
  unsigned long time0;
  unsigned long time1;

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
  }

  void turnOff() {
      digitalWrite(actuatorPinout.R_EN, LOW);
      digitalWrite(actuatorPinout.L_EN, LOW);
    }

  void initPinmode() {
    digitalWrite(actuatorPinout.R_EN, HIGH);
    digitalWrite(actuatorPinout.L_EN, HIGH);
  }

  void displayPinout() { // Don't spam call this it slows down the arduino like crazy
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

  PIDData getPIDState() {
    return PIDOutput;
  }
  
  //TODO this probably wasn't tested when created, ensure Extend and Retract physically do what they say
  void driveExtend(int speed) {
    // swap with driveRetract if this actually retracts ds instead of extends
    analogWrite(actuatorPinout.RPWM, 0);
    analogWrite(actuatorPinout.LPWM, speed);
  }
  
  void driveRetract(int speed) {
    // swap with driveExtend if this actually extends instead of retracts
    analogWrite(actuatorPinout.RPWM, speed);
    analogWrite(actuatorPinout.LPWM, 0);
  }

  void stopActuator() {
    analogWrite(actuatorPinout.RPWM, 0);
    analogWrite(actuatorPinout.LPWM, 0);
  }
 };


// ---------- PID Controller Functions ----------


PIDData PID(float setpoint, float currentVal, float prevError, float integral, float Kp, float Ki, float Kd, unsigned long time0, unsigned long time1) {
    unsigned long elapsedMs = time1 - time0;
    float dt = (elapsedMs) / 1000.0f; // must be in seconds

    if (dt <= 0) {
       float output = (prevError * Kp) + (integral * Ki);
       return {output, prevError, integral};    
    }


    float error = setpoint - currentVal;
    if (fabs(error) > DEAD_BAND) {
      integral += error * dt;
    }
    
    integral = constrain(integral, integralFloor, integralCeiling);

    float derivative = (error - prevError) / dt;
    
    float output = error * Kp + integral * Ki + derivative * Kd;

    return {constrain(output, -255.0f, 255.0f), error, integral};
    
}

void setup() {
  Serial.begin(9600);
  /* 
   *  Legacy code
  pinMode(RPWM1, OUTPUT);
  pinMode(LPWM1, OUTPUT);
  pinMode(R_EN1, OUTPUT);
  pinMode(L_EN1, OUTPUT);
  pinMode(feedbackPin, INPUT);

  digitalWrite(R_EN1, HIGH);
  digitalWrite(L_EN1, HIGH);
  stopActuator();
  */

  Actuator pitchActuator = Actuator(pitchActuatorPinout);
  Actuator yawActuator = Actuator(yawActuatorPinout);

  pitchActuator.turnOn();
  yawActuator.turnOn();
  pitchActuator.initPinmode();
  yawActuator.initPinmode();
  

  // Calculate neutral linkage length.
  float G = degrees(atan(A / B));
  float H = degrees(atan(F / E));

  float thetaNeutral = 180.0 - H - G;
  neutralLinkageLength = sqrt(
    C * C + D * D - 2.0 * C * D * cos(radians(thetaNeutral))
  );

  // Calculate actuator displacement required for the requested pitch.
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

  // Create an angle that completes one 360-degree cycle in CYCLE_SECONDS.
  float pitchPhase = 360.0 * (now % (unsigned long)(CYCLE_SECONDS * 1000.0))
              / (CYCLE_SECONDS * 1000.0);

  // Desired actuator movement relative to its neutral position.
  float pitchDesiredMovementIn = actuatorTravelForPitch * cos(radians(pitchPhase));
  float yawDesiredMovementIn = actuatorTravelForPitch * sin(radians(pitchPhase));

  // Convert relative physical travel into feedback target.
  float rawPerInch = (float)(EXTENDED_RAW - RETRACTED_RAW) / ACTUATOR_STROKE_IN;
  float pitchTargetRaw = NEUTRAL_RAW + pitchDesiredMovementIn * rawPerInch;
  float yawTargetRaw = NEUTRAL_RAW + yawDesiredMovementIn * rawPerInch;

  // Never command travel outside the calibrated actuator limits.
  pitchTargetRaw = constrain(pitchTargetRaw, EXTENDED_RAW, RETRACTED_RAW);
  yawTargetRaw = constrain(yawTargetRaw, EXTENDED_RAW, RETRACTED_RAW);

  int pitchActualRaw = pitchActuator.getFeedbackValue();
  float pitchError = pitchTargetRaw - pitchActualRaw;
  float absError = fabs(pitchError);

  int yawActualRaw = yawActuator.getFeedbackValue();
  float yawError = yawTargetRaw - yawActualRaw;
  float absYawError = fabs(yawError);

  pitchActuator.PIDInput(
    pitchTargetRaw, 
    pitchActualRaw, 
    pitchActuator.getPIDOutput().error, 
    pitchActuator.getPIDOutput().integral, 
    pitchActuatorGains.Kp, 
    pitchActuatorGains.Ki, 
    pitchActuatorGains.Kd, 
    lastControlTime, 
    now);

  yawActuator.PIDInput(
    yawTargetRaw, 
    yawActualRaw, 
    yawActuator.getPIDOutput().error, 
    yawActuator.getPIDOutput().integral, 
    yawActuatorGains.Kp, 
    yawActuatorGains.Ki, 
    yawActuatorGains.Kd, 
    lastControlTime, 
    now);


  if (fabs(pitchError) <= DEAD_BAND) {
    pitchActuator.stopActuator();
  } else if (pitchActuator.getPIDOutput().output > 0.0f) {
      pitchActuator.driveRetract((int)pitchActuator.getPIDOutput().output);
  } else {
    pitchActuator.driveExtend((int)-pitchActuator.getPIDOutput().output);
    }

  if (fabs(yawError) <= DEAD_BAND) {
    yawActuator.stopActuator();
  } else if (yawActuator.getPIDOutput().output > 0.0f) {
      yawActuator.driveRetract((int)yawActuator.getPIDOutput().output);
  } else {
    yawActuator.driveExtend((int)-yawActuator.getPIDOutput().output);
    }

  if (now - printControlTime >= PRINT_INTERVAL_MS) {
      Serial.print(pitchTargetRaw);
      Serial.print(", ");
      Serial.print(pitchActualRaw);
      Serial.print(", ");
      Serial.println(pitchError);
      Serial.println();
      Serial.print(yawTargetRaw);
      Serial.print(", ");
      Serial.print(yawActualRaw);
      Serial.print(", ");
      Serial.println(yawError);

      Serial.println();
      Serial.println();

      printControlTime = now;
  }


  lastControlTime = now;
  
  }
