#include <math.h>

#include "Arduino.h"

#include "Actuator.h"
#include "path.h"
#include "Functions.h"

// ---------- Motion settings ----------
const float PITCH_DEG = 7.0;
const unsigned long CONTROL_INTERVAL_MS = 25;

const float DEAD_BAND = 0.05;

// legacy target list
target angleTargets[] = {
  {7, 0, 0},
  {7.0, 7.0, 1},
  {0.0, 0.0, 2},
  {0.0, 0.0, ExIndex::WRAP()} // Tell program to wrap back to index 0
};


// {{x parametric function, y parametric function, index} duration (s)}
/*
ParametricPath anglePaths[] = {
    {{ParametricFunctions::goToSeven, ParametricFunctions::goToZero, 0}, 3},
    {{ParametricFunctions::circleX, ParametricFunctions::circleY, 1}, 10},
    {{ParametricFunctions::goToZero, ParametricFunctions::goToZero, 2}, 3},
    {{ParametricFunctions::goToZero, ParametricFunctions::goToZero, ExIndex::WRAP()}, 1} // Tell program to wrap back to index 0
};
*/

ParametricPath anglePaths[] = {
    {{ParametricFunctions::goToFifteen, ParametricFunctions::goToZero, 0}, 5},
    {{ParametricFunctions::goToZero, ParametricFunctions::goToZero, 1}, 5},
    {{ParametricFunctions::goToZero, ParametricFunctions::goToZero, ExIndex::WRAP()}, 1} // Tell program to wrap back to index 0
};

const int ANGLE_TARGET_COUNT = sizeof(angleTargets) / sizeof(angleTargets[0]);

const unsigned int ANGLE_PATH_COUNT = sizeof(anglePaths) / sizeof(anglePaths[0]);

unsigned long pathStartTime = 0;
bool pathFinished = false;

int lastTargetIndex = 0;

target currentAngleTarget = angleTargets[0];

// ---------- Print settings ----------
const unsigned long PRINT_INTERVAL_MS = 100;


// ---------- PID controller ----------

PIDData PitchPIDOutput = {0.0f, 0.0f, 0.0f};
PIDData YawPIDOutput = {0.0f, 0.0f, 0.0f};

struct Gains {
  float Kp;
  float Ki;
  float Kd;
};

Gains pitchActuatorGains = {125.00, 0.00, 1.00};
Gains yawActuatorGains = {20.00, 0.00, 0.00}; //TODO tune, Should be identitcal to pitch, but needs to be tested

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
// These pins work on Arduino Uno/Nano

const ActuatorPinout pitchActuatorPinout = {10, 11, 12, 13, A3};
const ActuatorPinout yawActuatorPinout = {6, 5, 4, 3, A1};


const int RETRACTED_RAW = 1021;
const int EXTENDED_RAW  = 196;

const int NEUTRAL_RAW = 600;

// Actuator stroke (in).
const float ACTUATOR_STROKE_IN = 4.0;

// ---------- Calculated linkage values ----------
float neutralLinkageLength;
float actuatorTravelForPitch;

unsigned long lastControlTime = 0;
unsigned long printControlTime = 0;

Actuator pitchActuator = Actuator(pitchActuatorPinout);
Actuator yawActuator = Actuator(yawActuatorPinout);

// ---------- Arduino Setup and Loop ----------

void setup() {
  Serial.begin(115200);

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

  pathStartTime = millis();
  lastControlTime = pathStartTime;
  printControlTime = millis();
}

void loop() {
  unsigned long now = millis();

  if (now - lastControlTime < CONTROL_INTERVAL_MS) {
    return;
  }

if (pathFinished) {
    pitchActuator.stopActuator();
    yawActuator.stopActuator();
    lastControlTime = now;
    return;
}

unsigned long pathTime = 0;
ParametricPath currentPath = getCurrentPath(anglePaths, ANGLE_PATH_COUNT, pathStartTime, now, &pathTime);
if (!currentPath.functions.index.isValid() || !currentPath.functions.xFunc || !currentPath.functions.yFunc) {
    pitchActuator.stopActuator();
    yawActuator.stopActuator();
    pathFinished = true;
    lastControlTime = now;
    return;
}

float pitchSetpointAngle = currentPath.functions.xFunc(pathTime);
float yawSetpointAngle = currentPath.functions.yFunc(pathTime);

float motorOutput = wantedPitchToPID(pitchActuator, pitchSetpointAngle, lastControlTime, now);

float pitchErrorDeg = pitchActuator.getPIDOutput().error;

if (fabs(pitchErrorDeg) <= DEAD_BAND) {
    pitchActuator.stopActuator();
} else if (motorOutput > 0) {
    pitchActuator.driveRetract((int)motorOutput);
} else {
    pitchActuator.driveExtend((int)-motorOutput);
}

float yawMotorOutput = wantedPitchToPID(yawActuator, yawSetpointAngle, lastControlTime, now);
float yawErrorDeg = yawActuator.getPIDOutput().error;

if (fabs(yawErrorDeg) <= DEAD_BAND) {
    yawActuator.stopActuator();
} else if (yawMotorOutput > 0) {
    yawActuator.driveRetract((int)yawMotorOutput);
} else {
    yawActuator.driveExtend((int)-yawMotorOutput);
}

  currentAngleTarget = targetSelector(angleTargets, ANGLE_TARGET_COUNT, lastTargetIndex, currentAngleTarget, pitchErrorDeg, yawErrorDeg, DEAD_BAND);
  lastTargetIndex = currentAngleTarget.index.getIndex();


  Serial.println();
  Serial.println();
  Serial.println("Yaw Motor Output: ");
  Serial.print(yawMotorOutput);
  Serial.println();
  Serial.println("Pitch Motor Output: ");
  Serial.print(motorOutput);
  Serial.println();
  Serial.println();

  if (now - printControlTime >= PRINT_INTERVAL_MS) {
      Serial.print(pitchSetpointAngle);
      Serial.print(", ");
      Serial.print(pitchSetpointAngle - pitchErrorDeg);
      Serial.print(", ");
      Serial.println(pitchErrorDeg);
      Serial.print(yawSetpointAngle);
      Serial.print(", ");
      Serial.print(yawSetpointAngle - yawErrorDeg);
      Serial.print(", ");
      Serial.println(yawErrorDeg);

      Serial.println();
      Serial.println();

      printControlTime = now;
  }


  lastControlTime = now;

  }
