/*
 * color_sensor.h — TCS3200 Color Sensor Abstraction
 * Maze Solver Robot — Arduino Nano
 */

#ifndef COLOR_SENSOR_H
#define COLOR_SENSOR_H

#include <Arduino.h>

// Color detection results
enum DetectedColor {
  COLOR_NONE,
  COLOR_RED,
  COLOR_GREEN,
  COLOR_BLUE,
  COLOR_BLACK,
  COLOR_WHITE
};

void colorInit();
int readRed();
int readGreen();
int readBlue();
DetectedColor detectColor();
const char* colorName(DetectedColor c);

#endif // COLOR_SENSOR_H
