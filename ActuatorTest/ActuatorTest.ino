// ============================================================
// BAREBONES YAW ACTUATOR / BTS7960 TEST
//
// Pinout:
// Arduino 6  -> RPWM
// Arduino 5  -> LPWM
// Arduino 4  -> R_EN
// Arduino 3  -> L_EN
// Arduino A1 -> Actuator feedback
//
// BTS7960 must have its OWN 12 V motor supply.
// Arduino GND and BTS7960 logic GND must be connected together.
// ============================================================

const int RPWM = 10;
const int LPWM = 11;
const int R_EN = 12;
const int L_EN = 13;

const int FEEDBACK_PIN = A3;

// Full PWM:
// 0   = off
// 255 = 100% duty cycle
const int MOTOR_SPEED = 120;


// ------------------------------------------------------------
// Setup
// ------------------------------------------------------------
void setup() {

  Serial.begin(115200);

  // PWM pins
  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);

  // BTS7960 enable pins
  pinMode(R_EN, OUTPUT);
  pinMode(L_EN, OUTPUT);

  // Actuator potentiometer feedback
  pinMode(FEEDBACK_PIN, INPUT);


  // Enable both sides of BTS7960
  digitalWrite(R_EN, HIGH);
  digitalWrite(L_EN, HIGH);


  // Start with motor stopped
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);

  Serial.println("Yaw actuator test starting...");
  delay(2200);
}


// ------------------------------------------------------------
// Motor functions
// ------------------------------------------------------------

void driveDirection1(int speed) {

  analogWrite(RPWM, speed);
  analogWrite(LPWM, 0);
}


void driveDirection2(int speed) {

  analogWrite(RPWM, 0);
  analogWrite(LPWM, speed);
}


void stopMotor() {

  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
}


// ------------------------------------------------------------
// Print potentiometer feedback
// ------------------------------------------------------------

void printFeedback() {

  int feedback = analogRead(FEEDBACK_PIN);

  Serial.print("Feedback A1: ");
  Serial.println(feedback);
}


// ------------------------------------------------------------
// Main test
// ------------------------------------------------------------

void loop() {

  // ==========================================================
  // DIRECTION 1
  // ==========================================================

  Serial.println("Direction 1 - FULL POWER");

  driveDirection1(MOTOR_SPEED);

  unsigned long startTime = millis();

  while (millis() - startTime < 2200) {

    printFeedback();
    delay(100);
  }


  // STOP
  stopMotor();

  Serial.println("STOP");
  delay(2000);


  // ==========================================================
  // DIRECTION 2
  // ==========================================================

  Serial.println("Direction 2 - FULL POWER");

  driveDirection2(MOTOR_SPEED);

  startTime = millis();

  while (millis() - startTime < 2200) {

    printFeedback();
    delay(100);
  }


  // STOP
  stopMotor();

  Serial.println("STOP");
  delay(2000);
}
