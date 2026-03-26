/*
 * color_sensor.cpp — TCS3200 Color Sensor Implementation
 * Maze Solver Robot — Arduino Nano
 * 
 * TCS3200 works by outputting a frequency proportional to light intensity.
 * We select RGB filters via S2/S3 and measure the output frequency period.
 * Lower pulseIn value = higher frequency = more of that color detected.
 */

#include "color_sensor.h"
#include "config.h"

void colorInit() {
  pinMode(COLOR_S0, OUTPUT);
  pinMode(COLOR_S1, OUTPUT);
  pinMode(COLOR_S2, OUTPUT);
  pinMode(COLOR_S3, OUTPUT);
  pinMode(COLOR_OUT, INPUT);
  pinMode(COLOR_OE, OUTPUT);
  digitalWrite(COLOR_OE, LOW); // Active Low enable
  
  // Set frequency scaling to 20% (good balance of speed/accuracy)
  #ifdef COLOR_FREQ_SCALE_20
    digitalWrite(COLOR_S0, HIGH);
    digitalWrite(COLOR_S1, LOW);
  #else
    // 100% scaling — faster but noisier
    digitalWrite(COLOR_S0, HIGH);
    digitalWrite(COLOR_S1, HIGH);
  #endif
}

// --------------- Raw Channel Readings ---------------
// Returns pulse width in µs (lower = stronger color)

int readRed() {
  digitalWrite(COLOR_S2, LOW);
  digitalWrite(COLOR_S3, LOW);
  delay(10);  // Settling time
  return pulseIn(COLOR_OUT, LOW, 50000);
}

int readGreen() {
  digitalWrite(COLOR_S2, HIGH);
  digitalWrite(COLOR_S3, HIGH);
  delay(10);
  return pulseIn(COLOR_OUT, LOW, 50000);
}

int readBlue() {
  digitalWrite(COLOR_S2, LOW);
  digitalWrite(COLOR_S3, HIGH);
  delay(10);
  return pulseIn(COLOR_OUT, LOW, 50000);
}

// --------------- Color Detection ---------------

DetectedColor detectColor() {
  int r = readRed();
  int g = readGreen();
  int b = readBlue();
  
  // Timeout / no reading
  if (r == 0 && g == 0 && b == 0) return COLOR_NONE;
  
  // Very high values = very low light = black surface
  if (r > 200 && g > 200 && b > 200) return COLOR_BLACK;
  
  // Very low values = very bright = white surface
  if (r < 30 && g < 30 && b < 30) return COLOR_WHITE;
  
  // Red: R is lowest (strongest), G and B are higher
  if (r < g && r < b && r >= COLOR_RED_MIN && r <= COLOR_RED_MAX) {
    if (g > r * 1.5 && b > r * 1.5) return COLOR_RED;
  }
  
  // Green: G is lowest (strongest), R and B are higher
  if (g < r && g < b && g >= COLOR_GREEN_MIN && g <= COLOR_GREEN_MAX) {
    if (r > g * 1.5 && b > g * 1.5) return COLOR_GREEN;
  }
  
  // Blue: B is lowest (strongest), R and G are higher
  if (b < r && b < g && b >= COLOR_BLUE_MIN && b <= COLOR_BLUE_MAX) {
    if (r > b * 1.5 && g > b * 1.5) return COLOR_BLUE;
  }
  
  return COLOR_NONE;
}

// --------------- Utility ---------------

const char* colorName(DetectedColor c) {
  switch (c) {
    case COLOR_RED:   return "RED";
    case COLOR_GREEN: return "GREEN";
    case COLOR_BLUE:  return "BLUE";
    case COLOR_BLACK: return "BLACK";
    case COLOR_WHITE: return "WHITE";
    default:          return "NONE";
  }
}
