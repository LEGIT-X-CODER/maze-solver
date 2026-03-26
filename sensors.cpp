/*
 * sensors.cpp — Ultrasonic Sensor Implementation
 * Maze Solver Robot — Arduino Nano
 * 
 * 3× HC-SR04 ultrasonic sensors (Left, Front, Right).
 * Uses median-of-3 filtering for noise reduction.
 */

#include "sensors.h"
#include "config.h"

void sensorsInit() {
  pinMode(US_LEFT_TRIG, OUTPUT);
  pinMode(US_LEFT_ECHO, INPUT);
  pinMode(US_FRONT_TRIG, OUTPUT);
  pinMode(US_FRONT_ECHO, INPUT);
  pinMode(US_RIGHT_TRIG, OUTPUT);
  pinMode(US_RIGHT_ECHO, INPUT);
}

// --------------- Raw Distance Reading ---------------

float readDistanceSingle(uint8_t trigPin, uint8_t echoPin) {
  // Ensure clean trigger
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  
  // Send 10µs trigger pulse
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  
  // Measure echo duration
  unsigned long duration = pulseIn(echoPin, HIGH, US_TIMEOUT);
  
  // No echo received — max range
  if (duration == 0) {
    return 999.0;
  }
  
  // Convert to cm: speed of sound = 343 m/s = 0.0343 cm/µs
  // Distance = (duration × 0.0343) / 2
  float distance = (duration * 0.0343) / 2.0;
  return distance;
}

// --------------- Median Filter ---------------

static float medianOfThree(float a, float b, float c) {
  if ((a >= b && a <= c) || (a <= b && a >= c)) return a;
  if ((b >= a && b <= c) || (b <= a && b >= c)) return b;
  return c;
}

float readDistance(uint8_t trigPin, uint8_t echoPin) {
  float readings[MEDIAN_SAMPLES];
  for (int i = 0; i < MEDIAN_SAMPLES; i++) {
    readings[i] = readDistanceSingle(trigPin, echoPin);
    if (i < MEDIAN_SAMPLES - 1) delayMicroseconds(200);
  }
  
  if (MEDIAN_SAMPLES == 3) {
    return medianOfThree(readings[0], readings[1], readings[2]);
  }
  // Fallback: return first reading
  return readings[0];
}

// --------------- Convenience Wrappers ---------------

float readLeft() {
  return readDistance(US_LEFT_TRIG, US_LEFT_ECHO);
}

float readFront() {
  return readDistance(US_FRONT_TRIG, US_FRONT_ECHO);
}

float readRight() {
  return readDistance(US_RIGHT_TRIG, US_RIGHT_ECHO);
}

// --------------- Boolean Wall Detection ---------------

bool wallLeft() {
  return readLeft() < WALL_THRESHOLD;
}

bool wallFront() {
  return readFront() < WALL_THRESHOLD;
}

bool wallRight() {
  return readRight() < WALL_THRESHOLD;
}
