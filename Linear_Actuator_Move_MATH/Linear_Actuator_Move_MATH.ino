#include <math.h>

// ---------- Motion settings ----------
const float PITCH_DEG = 7.0;
const float CYCLE_SECONDS = 10.0;  // One full sine-wave rotation
const unsigned long CONTROL_INTERVAL_MS = 25;

struct target {
  float xValue;
  float yValue;
  int index;
};

target angleTargets[] = {
  {7, 0, 0},
  {7.0, 7.0, 1},
  {0.0, 0.0, 2}
};

int lastTargetIndex = 0;

target currentAngleTarget = angleTargets[0];

// ---------- Print settings ----------
const unsigned long PRINT_INTERVAL_MS = 100;

// ---------- Bang-bang controller ----------
const float DEAD_BAND = 0.05; // TODO: Tune this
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

Gains pitchActuatorGains = {1.00, 0.00, 0.00}; //TODO tune, Should be identitcal to yaw but just in case
Gains yawActuatorGains = {1.00, 0.00, 0.00}; //TODO tune, Should be identitcal to yaw but just in case

const float integralCeiling = 1000000; //TODO: Tune
const float integralFloor = -1000000; //TODO: Tune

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

PIDData PID(float setpoint, float currentVal, float prevError,
            float integral, float Kp, float Ki, float Kd,
            unsigned long time0, unsigned long time1);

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

  void setPIDOutput(PIDData output) {
    PIDOutput = output;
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
 
Actuator pitchActuator = Actuator(pitchActuatorPinout);
Actuator yawActuator = Actuator(yawActuatorPinout);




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


float wantedPitchToPID(Actuator &actuator, float wantedPitchDeg) {

    int raw = actuator.getFeedbackValue();

    float actualPitchDeg = rawToPitchDeg(raw);

    PIDData previous = actuator.getPIDOutput();

    actuator.setSetpoint(wantedPitchDeg);
    actuator.setTime0(lastControlTime);
    actuator.setPIDState(
        actualPitchDeg,
        previous.error,
        previous.integral,
        millis()
    );
    actuator.PIDInput();

    return actuator.getPIDOutput().output;
}

// ---------- Target Selector -----------

int getTargetIndex(target targets[], target currentTarget) {
    for (int i = 0; i < sizeof(targets)/sizeof(targets[0]); i++) {
      if (currentTarget.xValue == targets[i].xValue && currentTarget.yValue == targets[i].yValue) {
        return i;
      }
    }
    return -1; // Not found
}

target targetSelector(target targets[], int lastIndex, target currentTarget, float error, float deadband) {
  int targetIndex;

    if (targets[lastIndex].xValue != currentTarget.xValue && targets[lastIndex].yValue != currentTarget.yValue) {
        targetIndex = getTargetIndex(targets, currentTarget);
    } else {
        targetIndex = lastIndex;
    }
    

    if (error <= deadband) {
        targetIndex++;
        if (targetIndex >= sizeof(targets)/sizeof(targets[0])) {
            targetIndex = 0; // Wrap around to the first target
        }
    }
    
    return {targets[targetIndex].xValue, targets[targetIndex].yValue, targetIndex};
}


// ---------- Arduino Setup and Loop ----------

void setup() {
  Serial.begin(9600);
  // Load startup gains; use setPIDGains() for subsequent tuning.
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

  target currentAngleTarget = targetSelector(angleTargets, lastTargetIndex, currentAngleTarget, fabs(pitchActuator.getPIDOutput().error), DEAD_BAND);
  lastTargetIndex = currentAngleTarget.index;

float phase = 2.0f * PI * (now / 1000.0f) / CYCLE_SECONDS;
float wantedPitchDeg = currentAngleTarget.xValue * cos(phase);
float wantedYawDeg = currentAngleTarget.yValue * sin(phase);

float motorOutput = wantedPitchToPID(pitchActuator, wantedPitchDeg);

float pitchErrorDeg = pitchActuator.getPIDOutput().error;

if (fabs(pitchErrorDeg) <= DEAD_BAND) {
    pitchActuator.stopActuator();
} else if (motorOutput > 0) {
    pitchActuator.driveRetract((int)motorOutput);
} else {
    pitchActuator.driveExtend((int)-motorOutput);
}

float yawMotorOutput = wantedPitchToPID(yawActuator, wantedYawDeg);
float yawErrorDeg = yawActuator.getPIDOutput().error;

if (fabs(yawErrorDeg) <= DEAD_BAND) {
    yawActuator.stopActuator();
} else if (yawMotorOutput > 0) {
    yawActuator.driveRetract((int)yawMotorOutput);
} else {
    yawActuator.driveExtend((int)-yawMotorOutput);
}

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
