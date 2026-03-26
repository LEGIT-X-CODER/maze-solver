/*
 * motors.h — L298N Motor Driver Abstraction
 * Maze Solver Robot — Arduino Nano
 */

#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>

void motorsInit();
void moveForward(int leftSpeed, int rightSpeed);
void moveBackward(int leftSpeed, int rightSpeed);
void stopMotors();

// Parameterless versions use config.h defaults (backward compat)
void turnLeft();
void turnRight();
void uTurn();

// Overloaded versions accept custom timing (from EEPROM)
void turnLeft(int ms);
void turnRight(int ms);
void uTurn(int ms);

// Differential speed for PID
void adjustMotors(int leftSpeed, int rightSpeed);

#endif // MOTORS_H
