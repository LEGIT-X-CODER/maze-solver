/*
 * motors.cpp — L298N Motor Driver Implementation
 * Maze Solver Robot — Arduino Nano
 * 
 * Differential drive: 2 DC motors via L298N H-bridge.
 * ENA/ENB control speed (PWM), IN1-IN4 control direction.
 */

#include "motors.h"
#include "config.h"

void motorsInit() {
  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);
  pinMode(MOTOR_IN3, OUTPUT);
  pinMode(MOTOR_IN4, OUTPUT);
  stopMotors();
}

// --------------- Basic Movement ---------------

void moveForward(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, MIN_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, MIN_SPEED, MAX_SPEED);
  
  // Left motor forward
  analogWrite(MOTOR_IN1, leftSpeed);
  digitalWrite(MOTOR_IN2, LOW);
  
  // Right motor forward
  analogWrite(MOTOR_IN3, rightSpeed);
  digitalWrite(MOTOR_IN4, LOW);
}

void moveBackward(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, MIN_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, MIN_SPEED, MAX_SPEED);
  
  // Left motor backward
  digitalWrite(MOTOR_IN1, LOW);
  analogWrite(MOTOR_IN2, leftSpeed);
  
  // Right motor backward
  digitalWrite(MOTOR_IN3, LOW);
  analogWrite(MOTOR_IN4, rightSpeed);
}

void stopMotors() {
  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, LOW);
  digitalWrite(MOTOR_IN3, LOW);
  digitalWrite(MOTOR_IN4, LOW);
}

// --------------- Turning (with default timing) ---------------

void turnLeft() {
  turnLeft(DEFAULT_TURN_90_DELAY);
}

void turnRight() {
  turnRight(DEFAULT_TURN_90_DELAY);
}

void uTurn() {
  uTurn(DEFAULT_TURN_180_DELAY);
}

// --------------- Turning (with custom timing from EEPROM) ---------------

void turnLeft(int ms) {
  // Left motor backward, Right motor forward
  digitalWrite(MOTOR_IN1, LOW);
  analogWrite(MOTOR_IN2, TURN_SPEED);
  analogWrite(MOTOR_IN3, TURN_SPEED);
  digitalWrite(MOTOR_IN4, LOW);
  
  delay(ms);
  stopMotors();
  delay(100); // Brief settling pause
}

void turnRight(int ms) {
  // Left motor forward, Right motor backward
  analogWrite(MOTOR_IN1, TURN_SPEED);
  digitalWrite(MOTOR_IN2, LOW);
  digitalWrite(MOTOR_IN3, LOW);
  analogWrite(MOTOR_IN4, TURN_SPEED);
  
  delay(ms);
  stopMotors();
  delay(100);
}

void uTurn(int ms) {
  // Spin in place for 180°
  analogWrite(MOTOR_IN1, TURN_SPEED);
  digitalWrite(MOTOR_IN2, LOW);
  digitalWrite(MOTOR_IN3, LOW);
  analogWrite(MOTOR_IN4, TURN_SPEED);
  
  delay(ms);
  stopMotors();
  delay(100);
}

// --------------- Differential Speed (for PID) ---------------

void adjustMotors(int leftSpeed, int rightSpeed) {
  // Determine direction for each motor
  if (leftSpeed >= 0) {
    analogWrite(MOTOR_IN1, constrain(leftSpeed, MIN_SPEED, MAX_SPEED));
    digitalWrite(MOTOR_IN2, LOW);
  } else {
    digitalWrite(MOTOR_IN1, LOW);
    leftSpeed = -leftSpeed;
    analogWrite(MOTOR_IN2, constrain(leftSpeed, MIN_SPEED, MAX_SPEED));
  }
  
  if (rightSpeed >= 0) {
    analogWrite(MOTOR_IN3, constrain(rightSpeed, MIN_SPEED, MAX_SPEED));
    digitalWrite(MOTOR_IN4, LOW);
  } else {
    digitalWrite(MOTOR_IN3, LOW);
    rightSpeed = -rightSpeed;
    analogWrite(MOTOR_IN4, constrain(rightSpeed, MIN_SPEED, MAX_SPEED));
  }
}
