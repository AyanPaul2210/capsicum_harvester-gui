#include <AccelStepper.h>
#include <Servo.h>  // Include standard Servo library

// --- PIN DEFINITIONS ---
// Steppers
#define M1_DIR 2
#define M1_STEP 3
#define M2_DIR 4
#define M2_STEP 5
#define M3_DIR 6
#define M3_STEP 7
#define M4_DIR 8
#define M4_STEP 9
#define M5_DIR 10
#define M5_STEP 11
#define M6_DIR 12
#define M6_STEP 13

// Limit Switches
//#define LIMIT_1 22
//#define LIMIT_2 23 
//#define LIMIT_3 24
//#define LIMIT_4 25
//#define LIMIT_5 26

// --- NEW: SENSOR & SERVO PINS ---
#define SERVO_1_PIN 22
#define SERVO_2_PIN 23

// --- CAR MOTOR PINS (DC motor via L298N or similar) ---
#define CAR_DIR_PIN          44   // Direction pin  (digital)
#define CAR_PWM_PIN          45   // PWM speed pin  (Mega PWM pins: 2-13, 44, 45, 46)
#define CAR_SPEED            220  // Default target PWM (0-255) if no speed in command
#define CAR_RAMP_STEP        8    // PWM units added/removed per ramp tick (higher = faster accel)
#define CAR_RAMP_INTERVAL_MS 20   // ms between each ramp tick (~50 Hz update rate)

// --- STEERING MOTOR PINS (IN1=30, IN2=32) ---
#define STEER_IN1_PIN 30  // IN1 HIGH + IN2 LOW  = Left
#define STEER_IN2_PIN 32  // IN1 LOW  + IN2 HIGH = Right

// Interface Type
#define MOTOR_INTERFACE 1

// Objects
AccelStepper motor1(MOTOR_INTERFACE, M1_STEP, M1_DIR);
AccelStepper motor2(MOTOR_INTERFACE, M2_STEP, M2_DIR);
AccelStepper motor3(MOTOR_INTERFACE, M3_STEP, M3_DIR);
AccelStepper motor4(MOTOR_INTERFACE, M4_STEP, M4_DIR);
AccelStepper motor5(MOTOR_INTERFACE, M5_STEP, M5_DIR);
AccelStepper motor6(MOTOR_INTERFACE, M6_STEP, M6_DIR);

Servo servo1;
Servo servo2;

// Global Variables
String inputString = "";
boolean stringComplete = false;

// Homing Offsets
long offset1 = 4000;
long offset2 = 4000;
long offset3 = 4000;
long offset4 = 800;
long offset5 = 2000;

// Sensor Settings
int detectionDistance = 15; // Trigger if object is closer than 15cm
bool hasTriggered = false;  // To prevent double triggering

// --- CAR SMOOTH SPEED STATE ---
// parseAndMove() sets carTargetPWM; loop() ramps carCurrentPWM toward it.
int  carCurrentPWM   = 0;   // actual PWM value currently applied
int  carTargetPWM    = 0;   // desired PWM set by last C: command
bool carDirectionFwd = true; // LOW=forward, HIGH=back
unsigned long lastCarRampMs = 0;

void setup() {
  Serial.begin(115200);
  inputString.reserve(200);
  
  // 1. Configure Switches
//  pinMode(LIMIT_1, INPUT_PULLUP);
 // pinMode(LIMIT_2, INPUT_PULLUP);
  //pinMode(LIMIT_3, INPUT_PULLUP);
  //pinMode(LIMIT_4, INPUT_PULLUP);
 // pi/nMode(LIMIT_5, INPUT_PULLUP);

  // 3. Configure Servos
  servo1.attach(SERVO_1_PIN);
  servo2.attach(SERVO_2_PIN);
  
  // Set Initial Servo Positions
  servo1.write(0);   // Gripper starts open (0 degrees)
  servo2.writeMicroseconds(1500);  // Continuous servo neutral (stopped)

  // 5. Configure Car Motor
  pinMode(CAR_DIR_PIN, OUTPUT);
  pinMode(CAR_PWM_PIN, OUTPUT);
  analogWrite(CAR_PWM_PIN, 0);   // Start stopped

  // 6. Configure Steering Motor
  pinMode(STEER_IN1_PIN, OUTPUT);
  pinMode(STEER_IN2_PIN, OUTPUT);
  digitalWrite(STEER_IN1_PIN, LOW);  // Start centred/stopped
  digitalWrite(STEER_IN2_PIN, LOW);

  // 4. Configure Motor Physics
  float maxSpeed = 1000.0;
  float accel = 500.0;
  motor1.setMaxSpeed(maxSpeed);    motor1.setAcceleration(accel);
  motor2.setMaxSpeed(maxSpeed);    motor2.setAcceleration(accel);
  motor3.setMaxSpeed(maxSpeed);    motor3.setAcceleration(accel);
  motor4.setMaxSpeed(maxSpeed);    motor4.setAcceleration(accel);
  motor5.setMaxSpeed(maxSpeed);    motor5.setAcceleration(accel);
  motor6.setMaxSpeed(maxSpeed);    motor6.setAcceleration(2500);

  motor3.setPinsInverted(true, false, false);
  

}

void loop() {
  // A. Check for Serial Commands (from ROS/Python)
  if (stringComplete) {
    parseAndMove();
    inputString = "";
    stringComplete = false;
  }

  // B. Smooth car speed ramp (non-blocking — runs every CAR_RAMP_INTERVAL_MS)
  unsigned long nowMs = millis();
  if (nowMs - lastCarRampMs >= CAR_RAMP_INTERVAL_MS) {
    lastCarRampMs = nowMs;
    if (carCurrentPWM < carTargetPWM) {
      carCurrentPWM = min(carCurrentPWM + CAR_RAMP_STEP, carTargetPWM);
      digitalWrite(CAR_DIR_PIN, carDirectionFwd ? LOW : HIGH);
      analogWrite(CAR_PWM_PIN, carCurrentPWM);
    } else if (carCurrentPWM > carTargetPWM) {
      carCurrentPWM = max(carCurrentPWM - CAR_RAMP_STEP, carTargetPWM);
      if (carCurrentPWM == 0) {
        analogWrite(CAR_PWM_PIN, 0);   // fully stopped
      } else {
        analogWrite(CAR_PWM_PIN, carCurrentPWM);
      }
    }
  }
}

// Ultrasonic check removed to allow ROS control


// --- EXISTING HOMING & MOVEMENT FUNCTIONS BELOW ---
// (Keep the rest of your functions exactly as they were)

void homeJoint(int id, AccelStepper &m, int pin, long offset) {
  // ... (Paste your existing homeJoint code here) ...
  m.setCurrentPosition(0);
  m.moveTo(100000); 
  while (digitalRead(pin) == HIGH) { m.run(); if (m.currentPosition() > 30000) break; }
  m.stop();
  m.move(-offset);
  m.runToPosition();
  m.setCurrentPosition(0);
}

void homeCoupledJoint(AccelStepper &m2, AccelStepper &m3, int pin, long offset) {
  // ... (Paste your existing homeCoupledJoint code here) ...
   m2.setCurrentPosition(0); m3.setCurrentPosition(0);
   m2.moveTo(100000); m3.moveTo(100000);
   while (digitalRead(pin) == HIGH) { m2.run(); m3.run(); }
   m2.stop(); m3.stop();
   m2.move(-offset); m3.move(-offset);
   while(m2.distanceToGo() != 0) { m2.run(); m3.run(); }
   m2.setCurrentPosition(0); m3.setCurrentPosition(0);
}

void serialEvent() {
  while (Serial.available()) {
    char inChar = (char)Serial.read();
    if (inChar == '\n') stringComplete = true;
    else inputString += inChar;
  }
}

void parseAndMove() {
  // --- STEERING COMMANDS ---
  // ST:LEFT  → IN1 HIGH, IN2 LOW  (turn left)
  // ST:RIGHT → IN1 LOW,  IN2 HIGH (turn right)
  // ST:STOP  → IN1 LOW,  IN2 LOW  (stop / centre)
  // NOTE: No "Done." reply — steering is independent of arm state machine.
  if (inputString.startsWith("ST:")) {
    String action = inputString.substring(3);
    action.trim();
    if (action == "LEFT") {
      digitalWrite(STEER_IN1_PIN, HIGH);
      digitalWrite(STEER_IN2_PIN, LOW);
    } else if (action == "RIGHT") {
      digitalWrite(STEER_IN1_PIN, LOW);
      digitalWrite(STEER_IN2_PIN, HIGH);
    } else if (action == "STOP") {
      digitalWrite(STEER_IN1_PIN, HIGH);
      digitalWrite(STEER_IN2_PIN, HIGH);
    }
    return;  // Do NOT print Done.
  }

  // --- CAR MOTOR COMMANDS ---
  // C:FORWARD[:<speed>]  → ramp up to speed (0-255) going forward
  // C:BACK[:<speed>]     → ramp up to speed going backward
  // C:STOP               → ramp down to 0 (smooth stop)
  // Actual PWM is updated in loop() every CAR_RAMP_INTERVAL_MS ms.
  // NOTE: No "Done." reply so robot_busy in ROS is NOT affected.
  if (inputString.startsWith("C:")) {
    String payload = inputString.substring(2);
    payload.trim();

    int colonIdx = payload.indexOf(':');
    String action;
    int speed = CAR_SPEED;
    if (colonIdx >= 0) {
      action = payload.substring(0, colonIdx);
      speed  = constrain(payload.substring(colonIdx + 1).toInt(), 0, 255);
    } else {
      action = payload;
    }

    if (action == "FORWARD") {
      carDirectionFwd = true;
      carTargetPWM    = speed;   // loop() ramps currentPWM up to this
    } else if (action == "BACK") {
      carDirectionFwd = false;
      carTargetPWM    = speed;
    } else if (action == "STOP") {
      carTargetPWM = 0;          // loop() ramps currentPWM down to 0
    }
    return;
  }

  // Check for Servo Commands
  if (inputString.startsWith("S1:")) {
    servo1.write(inputString.substring(3).toInt());
    Serial.println("Done.");
    return;
  }
  if (inputString.startsWith("S2:")) {
    // Continuous servo: value is pulse width in microseconds
    // 1300us = forward (close scissor), 1500us = stop, 1700us = reverse (open scissor)
    servo2.writeMicroseconds(inputString.substring(3).toInt());
    Serial.println("Done.");
    return;
  }

  // Parse Stepper Joint Targets
  long joint_targets[5];
  int currentIndex = 0;
  int commaIndex = inputString.indexOf(',');
  for(int i=0; i<5; i++) {
    if(commaIndex == -1) {
       joint_targets[i] = inputString.substring(currentIndex).toInt();
    } else {
       joint_targets[i] = inputString.substring(currentIndex, commaIndex).toInt();
       currentIndex = commaIndex + 1;
       commaIndex = inputString.indexOf(',', currentIndex);
    }
  }
  
  // Set all target positions
  motor1.moveTo(joint_targets[0]);
  motor2.moveTo(joint_targets[1]); 
  motor3.moveTo(joint_targets[1]);  // Coupled with motor2
  motor4.moveTo(joint_targets[2]);
  motor5.moveTo(joint_targets[3]);
  motor6.moveTo(joint_targets[4]);
  
  // Run all motors SIMULTANEOUSLY until all reach their targets
  while (motor1.distanceToGo() != 0 || 
         motor2.distanceToGo() != 0 || 
         motor4.distanceToGo() != 0 || 
         motor5.distanceToGo() != 0 || 
         motor6.distanceToGo() != 0) {
    motor1.run();
    motor2.run();
    motor3.run();
    motor4.run();
    motor5.run();
    motor6.run();
  }
  
  Serial.println("Done.");
}
