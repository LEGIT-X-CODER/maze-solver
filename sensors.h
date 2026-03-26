/*
 * sensors.h — Ultrasonic Sensor Abstraction (HC-SR04 × 3)
 * Maze Solver Robot — Arduino Nano
 */

#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>

void sensorsInit();
float readDistance(uint8_t trigPin, uint8_t echoPin);
float readLeft();
float readFront();
float readRight();
bool wallLeft();
bool wallFront();
bool wallRight();

#endif // SENSORS_H
