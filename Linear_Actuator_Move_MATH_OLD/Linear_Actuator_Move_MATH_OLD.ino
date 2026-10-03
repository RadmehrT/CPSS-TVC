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

const int RPWM = 6;
const int LPWM = 5;
const int R_EN = 4;
const int L_EN = 3;

const int FEEDBACK_PIN = A1;

// PWM:
// 0   = off
// 255 = 100% duty cycle
const int MOTOR_SPEED = 120;


// ------------------------------------------------------------
// Setup
// ------------------------------------------------------------
void setup() {

  Serial.begin(115200);

  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);

  pinMode(R_EN, OUTPUT);
  pinMode(L_EN, OUTPUT);

  pinMode(FEEDBACK_PIN, INPUT);

  // Enable BTS7960
  digitalWrite(R_EN, HIGH);
  digitalWrite(L_EN, HIGH);

  // Start stopped
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);

  Serial.println("Yaw actuator test starting...");
  Serial.println();

  Serial.print("Initial RAW A1: ");
  Serial.println(analogRead(FEEDBACK_PIN));

  delay(5000);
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
// Print raw potentiometer feedback
// ------------------------------------------------------------

void printFeedback() {

  int raw = analogRead(FEEDBACK_PIN);

  Serial.print("RAW A1 = ");
  Serial.println(raw);
}


// ------------------------------------------------------------
// Main test
// ------------------------------------------------------------

void loop() {

  // ==========================================================
  // DIRECTION 1
  // ==========================================================

  Serial.println();
  Serial.println("==============================");
  Serial.println("DIRECTION 1");
  Serial.print("Starting RAW: ");
  Serial.println(analogRead(FEEDBACK_PIN));
  Serial.println("==============================");

  driveDirection1(MOTOR_SPEED);

  unsigned long startTime = millis();

  while (millis() - startTime < 2000) {

    printFeedback();

    delay(100);
  }

  stopMotor();

  Serial.print("Direction 1 ending RAW: ");
  Serial.println(analogRead(FEEDBACK_PIN));

  Serial.println("STOP");
  Serial.println();

  // Keep printing RAW while stopped too
  startTime = millis();

  while (millis() - startTime < 2000) {

    Serial.print("STOPPED RAW A1 = ");
    Serial.println(analogRead(FEEDBACK_PIN));

    delay(100);
  }


  // ==========================================================
  // DIRECTION 2
  // ==========================================================

  Serial.println();
  Serial.println("==============================");
  Serial.println("DIRECTION 2");
  Serial.print("Starting RAW: ");
  Serial.println(analogRead(FEEDBACK_PIN));
  Serial.println("==============================");

  driveDirection2(MOTOR_SPEED);

  startTime = millis();

  while (millis() - startTime < 2000) {

    printFeedback();

    delay(100);
  }

  stopMotor();

  Serial.print("Direction 2 ending RAW: ");
  Serial.println(analogRead(FEEDBACK_PIN));

  Serial.println("STOP");
  Serial.println();

  // Keep printing RAW while stopped
  startTime = millis();

  while (millis() - startTime < 2000) {

    Serial.print("STOPPED RAW A1 = ");
    Serial.println(analogRead(FEEDBACK_PIN));

    delay(100);
  }
}
