#ifndef _SPARKMOTOR_H_
#define _SPARKMOTOR_H_
// #include <Arduino.h>
// Motor control pin definitions
#define RPWM_L 25  // Right PWM pin for the left motor (forward)
#define LPWM_L 26  // Left PWM pin for the left motor (backward)
// #define EN_L PA11   // Enable pin for the left motor

#define RPWM_R 27  // Right PWM pin for the right motor (forward)
#define LPWM_R 13  // Left PWM pin for the right motor (backward)
// #define EN_R PA10  // Enable pin for the right motor

// Setup function to initialize motor pins
void MotorSetup() {
  pinMode(RPWM_L, OUTPUT);
  pinMode(LPWM_L, OUTPUT);
//   pinMode(EN_L, OUTPUT);

  pinMode(RPWM_R, OUTPUT);
  pinMode(LPWM_R, OUTPUT);
//   pinMode(EN_R, OUTPUT);

  // Initially disable motors
//   digitalWrite(EN_L, LOW);
//   digitalWrite(EN_R, LOW);
}

// Motor control function
void Motor(int spl, int spr) {
  // Limit motor speeds to a maximum of 100
  spl = constrain(spl, -100, 100);
  spr = constrain(spr, -100, 100);

  // Control left motor
  if (spl != 0) {
    // digitalWrite(EN_L, HIGH);  // Enable left motor
    if (spl > 0) {
      analogWrite(RPWM_L, map(spl, 0, 100, 0, 255));  // Forward
      analogWrite(LPWM_L, 0);                         // Stop backward
    } else {
      analogWrite(LPWM_L, map(-spl, 0, 100, 0, 255)); // Backward
      analogWrite(RPWM_L, 0);                         // Stop forward
    }
  } else {
    // Stop the left motor
    // digitalWrite(EN_L, LOW);
    analogWrite(RPWM_L, 0);
    analogWrite(LPWM_L, 0);
  }

  // Control right motor
  if (spr != 0) {
    // digitalWrite(EN_R, HIGH);  // Enable right motor
    if (spr > 0) {
      analogWrite(RPWM_R, map(spr, 0, 100, 0, 255));  // Forward
      analogWrite(LPWM_R, 0);                         // Stop backward
    } else {
      analogWrite(LPWM_R, map(-spr, 0, 100, 0, 255)); // Backward
      analogWrite(RPWM_R, 0);                         // Stop forward
    }
  } else {
    // Stop the right motor
    // digitalWrite(EN_R, LOW);
    analogWrite(RPWM_R, 0);
    analogWrite(LPWM_R, 0);
  }
}

#endif
