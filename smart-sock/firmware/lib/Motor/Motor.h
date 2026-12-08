/**
 * @file    Motor.h
 * @brief Controls eight motors for spatial haptic cues on the lower leg.
 *
 * Four motors are mounted on the front and four on the back.
 *
 *   Front of leg             Back of leg
 *     [0] [1]    Upper row     [4] [5]
 *     [2] [3]    Lower row     [6] [7]
 *
 * Playback and motor control:
 *   Call Motor_Init before using Motor_SetSpeed or Motor_StopAll.
 *   Motor_RunPattern returns after playback finishes.
 *   For non-blocking playback, call Motor_StartPattern and then Motor_Update in loop.
 */

#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

#define MOTOR_NUM  8          // Number of motors.

// Motor control

void Motor_Init(void);
void Motor_SetSpeed(uint8_t index, uint8_t speed);  // index=0~7, speed=0~255
void Motor_Stop(uint8_t index);
void Motor_StopAll(void);

// Spatial haptic patterns

typedef enum {
    PATTERN_UP_SWEEP,          // Up sweep.
    PATTERN_DOWN_SWEEP,        // Down sweep.
    PATTERN_LEFT_SWEEP,        // Left sweep.
    PATTERN_RIGHT_SWEEP,       // Right sweep.
    PATTERN_PULSE,             // Pulse.
    PATTERN_CIRCLE_CW,         // Clockwise circle.
    PATTERN_CIRCLE_CCW,        // Counterclockwise circle.
    PATTERN_POINT,             // Activate one motor at a time.
    PATTERN_COUNT
} MotorPattern;

// Run a pattern and wait for playback to finish.
void Motor_RunPattern(MotorPattern pattern);

// For non-blocking playback, call Motor_Update in the main loop.
void Motor_StartPattern(MotorPattern pattern);   // Start playback.
void Motor_StartPulse(uint8_t mask, uint8_t speed, uint16_t durationMs);
void Motor_Update(void);                          // Advance the current pattern.
bool Motor_IsPatternActive(void);                 // Check whether a pattern is playing.
void Motor_StopPattern(void);                     // Stop the current pattern immediately.
const char* Motor_PatternName(MotorPattern pattern);

#endif
