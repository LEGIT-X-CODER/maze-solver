/*
 * config.h — Shared Pin Definitions & Tunables
 * Maze Solver Robot — Arduino Nano
 * 
 * All pin assignments and configurable parameters live here.
 * Modify thresholds to calibrate for your specific maze dimensions.
 */

#ifndef CONFIG_H
#define CONFIG_H

#include <EEPROM.h>

// ============================================================
//  ULTRASONIC SENSOR PINS (HC-SR04 × 3)
// ============================================================
#define US_LEFT_TRIG   11
#define US_LEFT_ECHO   12
#define US_FRONT_TRIG  7
#define US_FRONT_ECHO  8
#define US_RIGHT_TRIG  2
#define US_RIGHT_ECHO  3

// ============================================================
//  L298N MOTOR DRIVER PINS (4-Pin PWM)
// ============================================================
#define MOTOR_IN1      5    // Left motor PWM
#define MOTOR_IN2      6    // Left motor PWM
#define MOTOR_IN3      9    // Right motor PWM
#define MOTOR_IN4      10   // Right motor PWM

// ============================================================
//  TCS3200 COLOR SENSOR PINS
// ============================================================
#define COLOR_S0       A0   // Frequency scaling
#define COLOR_S1       A1   // Frequency scaling
#define COLOR_S2       A2   // Filter selection
#define COLOR_S3       A3   // Filter selection
#define COLOR_OUT      A4   // Frequency output
#define COLOR_OE       A5   // Output Enable (Active Low)

// ============================================================
//  (No button — fully automatic boot sequence)
// ============================================================

// ============================================================
//  MOTOR DEFAULT PARAMETERS (used if EEPROM is empty)
// ============================================================
#define DEFAULT_LEFT_BASE_SPEED   150
#define DEFAULT_RIGHT_BASE_SPEED  150
#define TURN_SPEED                130   // Speed during turns (0-255)
#define MAX_SPEED                 255
#define MIN_SPEED                 0

// Turn timing defaults — will be overridden by EEPROM values
#define DEFAULT_TURN_90_DELAY   400   // ms for a 90° in-place turn
#define DEFAULT_TURN_180_DELAY  800   // ms for a 180° U-turn
#define FORWARD_STEP            200   // ms for one forward step after a turn

// Delay before/after turns to let PID settle
#define DEFAULT_DELAY_BEFORE_TURN  50    // ms — stop and settle before turn
#define DEFAULT_DELAY_AFTER_TURN   50    // ms — settle after turn before PID

// ============================================================
//  ULTRASONIC SENSOR PARAMETERS
// ============================================================
#define WALL_THRESHOLD     15    // cm — closer = wall present
#define US_TIMEOUT         20000 // µs — max echo wait (~340cm)
#define MEDIAN_SAMPLES     3     // readings per measurement

// Desired wall-following distance for PID
#define WALL_FOLLOW_DIST   10    // cm — ideal distance from wall

// ============================================================
//  PID DEFAULT PARAMETERS (used if EEPROM is empty)
// ============================================================
#define DEFAULT_KP         8.0   // Proportional gain
#define DEFAULT_KI         0.0   // Integral gain (usually 0 for maze)
#define DEFAULT_KD         4.0   // Derivative gain

// ============================================================
//  COLOR SENSOR THRESHOLDS
//  Calibrate using the debug tool! These are starting values.
// ============================================================
#define COLOR_RED_MIN      20
#define COLOR_RED_MAX      80
#define COLOR_GREEN_MIN    50
#define COLOR_GREEN_MAX    120
#define COLOR_BLUE_MIN     40
#define COLOR_BLUE_MAX     110

// ============================================================
//  FLOOD FILL MAZE GRID SIZE
// ============================================================
#define MAZE_ROWS        8
#define MAZE_COLS        8

// ============================================================
//  COLOR SENSOR FREQUENCY SCALING
//  Options: 0%=OFF, 2%, 20%, 100%
//  20% is recommended for Arduino
// ============================================================
#define COLOR_FREQ_SCALE_20   // Use 20% frequency scaling

// ============================================================
//  MISCELLANEOUS
// ============================================================
#define LED_PIN          LED_BUILTIN   // Status LED
#define LOOP_DELAY       50            // ms — main loop delay
#define CELEBRATION_BLINKS  5          // LED blinks on maze solved

// ============================================================
//  EEPROM ADDRESS MAP
//  All tunable parameters stored for persistence across reboots.
//  Magic byte at address 0 indicates valid data (0xAB).
// ============================================================
#define EEPROM_MAGIC_BYTE       0xAB

#define EEPROM_ADDR_MAGIC       0     // uint8_t  (1 byte)
#define EEPROM_ADDR_BASE_SPEED_L 1    // int      (2 bytes)  → address 1-2
#define EEPROM_ADDR_TURN90      3     // int      (2 bytes)  → address 3-4
#define EEPROM_ADDR_UTURN       5     // int      (2 bytes)  → address 5-6
#define EEPROM_ADDR_KP          7     // float    (4 bytes)  → address 7-10
#define EEPROM_ADDR_KI          11    // float    (4 bytes)  → address 11-14
#define EEPROM_ADDR_KD          15    // float    (4 bytes)  → address 15-18
#define EEPROM_ADDR_DELAY_BEF   19    // int      (2 bytes)  → address 19-20
#define EEPROM_ADDR_DELAY_AFT   21    // int      (2 bytes)  → address 21-22
#define EEPROM_ADDR_BASE_SPEED_R 23   // int      (2 bytes)  → address 23-24

// End-point color storage
#define EEPROM_ADDR_END_R       33    // int      (2 bytes)
#define EEPROM_ADDR_END_G       35    // int      (2 bytes)
#define EEPROM_ADDR_END_B       37    // int      (2 bytes)
#define EEPROM_ADDR_END_VALID   39    // uint8_t  (1 byte)

// Color match tolerance
#define COLOR_TOL               25    // ±25 raw counts per channel

// ============================================================
//  EEPROM HELPER FUNCTIONS
//  Load all tunable values from EEPROM, or fall back to defaults.
// ============================================================

// Runtime variables — declare these in your .ino file:
//   int   leftBaseSpeed, rightBaseSpeed, turn90Time, uTurnTime, delayBeforeTurn, delayAfterTurn;
//   float pidKp, pidKi, pidKd;

inline void loadFromEEPROM(int &leftBaseSpeed, int &rightBaseSpeed, int &turn90Time, int &uTurnTime,
                           float &pidKp, float &pidKi, float &pidKd,
                           int &delayBeforeTurn, int &delayAfterTurn)
{
  uint8_t magic;
  EEPROM.get(EEPROM_ADDR_MAGIC, magic);

  if (magic == EEPROM_MAGIC_BYTE) {
    // Valid data exists — load everything
    EEPROM.get(EEPROM_ADDR_BASE_SPEED_L, leftBaseSpeed);
    EEPROM.get(EEPROM_ADDR_BASE_SPEED_R, rightBaseSpeed);
    EEPROM.get(EEPROM_ADDR_TURN90,     turn90Time);
    EEPROM.get(EEPROM_ADDR_UTURN,      uTurnTime);
    EEPROM.get(EEPROM_ADDR_KP,         pidKp);
    EEPROM.get(EEPROM_ADDR_KI,         pidKi);
    EEPROM.get(EEPROM_ADDR_KD,         pidKd);
    EEPROM.get(EEPROM_ADDR_DELAY_BEF,  delayBeforeTurn);
    EEPROM.get(EEPROM_ADDR_DELAY_AFT,  delayAfterTurn);
  } else {
    // No valid data — use defaults from config.h
    leftBaseSpeed   = DEFAULT_LEFT_BASE_SPEED;
    rightBaseSpeed  = DEFAULT_RIGHT_BASE_SPEED;
    turn90Time      = DEFAULT_TURN_90_DELAY;
    uTurnTime       = DEFAULT_TURN_180_DELAY;
    pidKp           = DEFAULT_KP;
    pidKi           = DEFAULT_KI;
    pidKd           = DEFAULT_KD;
    delayBeforeTurn = DEFAULT_DELAY_BEFORE_TURN;
    delayAfterTurn  = DEFAULT_DELAY_AFTER_TURN;
  }
}

#endif // CONFIG_H
