/**
 * @file    Motor.cpp
 * @brief Controls eight motors for spatial haptic cues on the lower leg.
 *
 * The front and back each have four motors in a 2-by-2 layout.
 * Front: upper left 0, upper right 1, lower left 2, lower right 3.
 * Back: upper left 4, upper right 5, lower left 6, lower right 7.
 *
 * Each motor has a dedicated ESP32 LEDC PWM channel. ledcSetup and
 * ledcAttachPin belong to Arduino-ESP32 core 2.x; core 3.x replaced them.
 * Motor_RunPattern blocks. Motor_StartPattern and Motor_Update are non-blocking.
 */

#include "Motor.h"

// GPIO pin by motor index.
static const uint8_t motorPins[MOTOR_NUM] = {
    11, 15, 3,  6,   // Front motors 0 through 3.
    4,  5,  12, 18   // Back motors 4 through 7.
};

// Motor control

void Motor_Init(void) {
    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        ledcSetup(i, 500, 8);   // Use 500 Hz PWM for the ERM vibration motors.
        ledcAttachPin(motorPins[i], i);
        ledcWrite(i, 0);
    }
}

void Motor_SetSpeed(uint8_t index, uint8_t speed) {
    if (index >= MOTOR_NUM) return;
    ledcWrite(index, speed);
}

void Motor_Stop(uint8_t index) {
    if (index >= MOTOR_NUM) return;
    ledcWrite(index, 0);
}

void Motor_StopAll(void) {
    for (uint8_t i = 0; i < MOTOR_NUM; i++) ledcWrite(i, 0);
}

// Pattern display names

const char* Motor_PatternName(MotorPattern pattern) {
    switch (pattern) {
    case PATTERN_UP_SWEEP:       return "Up sweep";
    case PATTERN_DOWN_SWEEP:     return "Down sweep";
    case PATTERN_LEFT_SWEEP:     return "Left sweep";
    case PATTERN_RIGHT_SWEEP:    return "Right sweep";
    case PATTERN_PULSE:          return "Pulse";
    case PATTERN_CIRCLE_CW:      return "Clockwise";
    case PATTERN_CIRCLE_CCW:     return "Counterclockwise";
    case PATTERN_POINT:          return "Point";
    default:                     return "";
    }
}

// Non-blocking pattern playback

// Each step specifies a motor mask, speed, and duration in milliseconds.
// Mask bits 0 through 7 select the matching motors. 0xFF selects all eight.
// A zero mask, speed, and duration mark the end of the pattern.
typedef struct { uint8_t mask; uint8_t speed; uint16_t duration; } Step_t;

// Sweep patterns.
//
// Each comment below lists the motors a step drives, by index and by position
// in the layout described at the top of this file (F is front, B is back).
//
// NOTE: The pattern names do not match that layout. "Up" moves from right to
// left and "Down" from left to right. "Left" moves up the front of the leg
// while moving down the back, and "Right" does the reverse. Either the motors
// are mounted differently from the layout diagram or the tables need revising;
// check against the physical sock before changing either.

// "Up" sweep: motors 3 and 5, then motors 2 and 4, then a pause.
static const Step_t STEPS_UP_SWEEP[] PROGMEM = {
    { 0x28, 255, 500 },  // Motors 3 (F lower right) and 5 (B upper right).
    { 0x14, 255, 500 },  // Motors 2 (F lower left) and 4 (B upper left).
    { 0x00, 0,   1000 },  // Pause all motors for one second.
    { 0x00, 0, 0 }
};

// "Down" sweep: motors 0 and 6, then motors 1 and 7, then a pause.
static const Step_t STEPS_DOWN_SWEEP[] PROGMEM = {
    { 0x41, 255, 500 },  // Motors 0 (F upper left) and 6 (B lower left).
    { 0x82, 255, 500 },  // Motors 1 (F upper right) and 7 (B lower right).
    { 0x00, 0,   1000 },  // Pause all motors for one second.
    { 0x00, 0, 0 }
};

// "Left" sweep: front lower row with back upper row, then front upper row
// with back lower row, then a pause.
static const Step_t STEPS_LEFT_SWEEP[] PROGMEM = {
    { 0x3C, 255, 500 },  // Motors 2, 3 (F lower) and 4, 5 (B upper).
    { 0xC3, 255, 500 },  // Motors 0, 1 (F upper) and 6, 7 (B lower).
    { 0x00, 0,   1000 },  // Pause all motors for one second.
    { 0x00, 0, 0 }
};

// "Right" sweep: the "Left" sweep in reverse order.
static const Step_t STEPS_RIGHT_SWEEP[] PROGMEM = {
    { 0xC3, 255, 500 },  // Motors 0, 1 (F upper) and 6, 7 (B lower).
    { 0x3C, 255, 500 },  // Motors 2, 3 (F lower) and 4, 5 (B upper).
    { 0x00, 0,   1000 },  // Pause all motors for one second.
    { 0x00, 0, 0 }
};

// Point pattern: activate each of the eight motors for 500 ms.
static const Step_t STEPS_POINT[] PROGMEM = {
    { 0x01, 255, 500 }, { 0x02, 255, 500 },
    { 0x04, 255, 500 }, { 0x08, 255, 500 },
    { 0x10, 255, 500 }, { 0x20, 255, 500 },
    { 0x40, 255, 500 }, { 0x80, 255, 500 },
    { 0x00, 0, 0 }
};

// "Clockwise" sequence by motor index. Each motor runs for 500 ms, and the
// sequence plays twice.
//
// NOTE: Against the layout at the top of this file, this order is not a single
// loop around the leg. It circles the upper row (0, 1, 5, 4), jumps diagonally
// to the front lower row, and circles the lower row in the opposite direction
// (3, 2, 6, 7). This may be one reason rotating cues were harder to recognize
// than single motors. Confirm the physical placement before changing it.
#define CIRCLE_STEPS 8
static const uint8_t circleCW[CIRCLE_STEPS]  = { 0, 1, 5, 4, 3, 2, 6, 7 };
// "Counterclockwise" sequence: the same order reversed.
static const uint8_t circleCCW[CIRCLE_STEPS] = { 7, 6, 2, 3, 4, 5, 1, 0 };

// Pulse: all motors at full speed, switching on or off every 400 ms for four flashes.
#define PULSE_FLASHES 4

// Playback state
static MotorPattern activePattern;
static bool         patternActive = false;
static uint8_t      stepIdx = 0;
static unsigned long stepStart = 0;
static uint8_t      cycleCount = 0;
static bool         pulseActive = false;
static uint32_t     pulseStart = 0;
static uint16_t     pulseDuration = 0;

static void applyStepMask(uint8_t mask, uint8_t speed) {
    if (mask == 0xFF) {
        for (int i = 0; i < MOTOR_NUM; i++) Motor_SetSpeed(i, speed);
    } else {
        for (int i = 0; i < MOTOR_NUM; i++) {
            if (mask & (1 << i)) Motor_SetSpeed(i, speed);
            else Motor_SetSpeed(i, 0);
        }
    }
}

static bool startNextTabStep(const Step_t* tab) {
    Step_t s;
    memcpy_P(&s, &tab[stepIdx], sizeof(Step_t));
    if (s.mask == 0 && s.speed == 0 && s.duration == 0) {
        for (int i = 0; i < MOTOR_NUM; i++) Motor_SetSpeed(i, 0);
        patternActive = false;
        return false;
    }
    applyStepMask(s.mask, s.speed);
    stepStart = millis();
    stepIdx++;
    return true;
}

// Public interface

void Motor_StartPattern(MotorPattern pattern) {
    if (pattern >= PATTERN_COUNT) return;
    pulseActive = false;
    activePattern = pattern;
    stepIdx = 0;
    cycleCount = 0;
    patternActive = true;
    stepStart = millis();

    if (pattern == PATTERN_PULSE) {
        applyStepMask(0xFF, 255);
        stepIdx = 1;
    } else if (pattern == PATTERN_CIRCLE_CW) {
        applyStepMask(1 << circleCW[0], 255);
        stepIdx = 1;
    } else if (pattern == PATTERN_CIRCLE_CCW) {
        applyStepMask(1 << circleCCW[0], 255);
        stepIdx = 1;
    } else if (pattern == PATTERN_POINT) {
        Step_t s; memcpy_P(&s, &STEPS_POINT[0], sizeof(Step_t));
        applyStepMask(s.mask, s.speed);
        stepIdx = 1;
    } else {
        const Step_t* tab = STEPS_UP_SWEEP;
        if (pattern == PATTERN_DOWN_SWEEP) tab = STEPS_DOWN_SWEEP;
        else if (pattern == PATTERN_LEFT_SWEEP) tab = STEPS_LEFT_SWEEP;
        else if (pattern == PATTERN_RIGHT_SWEEP) tab = STEPS_RIGHT_SWEEP;
        Step_t s; memcpy_P(&s, &tab[0], sizeof(Step_t));
        applyStepMask(s.mask, s.speed);
        stepIdx = 1;
    }
}

void Motor_StartPulse(uint8_t mask, uint8_t speed, uint16_t durationMs) {
    patternActive = false;
    pulseActive = true;
    pulseStart = millis();
    pulseDuration = durationMs;
    applyStepMask(mask, speed);
}

void Motor_Update(void) {
    if (pulseActive) {
        if (millis() - pulseStart >= pulseDuration) {
            pulseActive = false;
            Motor_StopAll();
        }
        return;
    }
    if (!patternActive) return;
    unsigned long now = millis();

    switch (activePattern) {
        case PATTERN_UP_SWEEP: {
            Step_t s; memcpy_P(&s, &STEPS_UP_SWEEP[stepIdx - 1], sizeof(Step_t));
            if (now - stepStart >= s.duration) startNextTabStep(STEPS_UP_SWEEP);
            break;
        }
        case PATTERN_DOWN_SWEEP: {
            Step_t s; memcpy_P(&s, &STEPS_DOWN_SWEEP[stepIdx - 1], sizeof(Step_t));
            if (now - stepStart >= s.duration) startNextTabStep(STEPS_DOWN_SWEEP);
            break;
        }
        case PATTERN_LEFT_SWEEP: {
            Step_t s; memcpy_P(&s, &STEPS_LEFT_SWEEP[stepIdx - 1], sizeof(Step_t));
            if (now - stepStart >= s.duration) startNextTabStep(STEPS_LEFT_SWEEP);
            break;
        }
        case PATTERN_RIGHT_SWEEP: {
            Step_t s; memcpy_P(&s, &STEPS_RIGHT_SWEEP[stepIdx - 1], sizeof(Step_t));
            if (now - stepStart >= s.duration) startNextTabStep(STEPS_RIGHT_SWEEP);
            break;
        }
        case PATTERN_POINT: {
            Step_t s; memcpy_P(&s, &STEPS_POINT[stepIdx - 1], sizeof(Step_t));
            if (now - stepStart >= s.duration) startNextTabStep(STEPS_POINT);
            break;
        }
        case PATTERN_PULSE: {
            if (now - stepStart >= 400) {
                applyStepMask(0xFF, (stepIdx & 1) ? 0 : 255);
                stepStart = now; stepIdx++;
                if (stepIdx >= PULSE_FLASHES * 2) {
                    for (int i = 0; i < MOTOR_NUM; i++) Motor_SetSpeed(i, 0);
                    patternActive = false;
                }
            }
            break;
        }
        case PATTERN_CIRCLE_CW: {
            if (now - stepStart >= 500) {
                if (stepIdx >= CIRCLE_STEPS) {
                    cycleCount++;
                    if (cycleCount >= 2) {
                        for (int i = 0; i < MOTOR_NUM; i++) Motor_SetSpeed(i, 0);
                        patternActive = false; break;
                    }
                    stepIdx = 0;
                }
                applyStepMask(1 << circleCW[stepIdx], 255);
                stepStart = now; stepIdx++;
            }
            break;
        }
        case PATTERN_CIRCLE_CCW: {
            if (now - stepStart >= 500) {
                if (stepIdx >= CIRCLE_STEPS) {
                    cycleCount++;
                    if (cycleCount >= 2) {
                        for (int i = 0; i < MOTOR_NUM; i++) Motor_SetSpeed(i, 0);
                        patternActive = false; break;
                    }
                    stepIdx = 0;
                }
                applyStepMask(1 << circleCCW[stepIdx], 255);
                stepStart = now; stepIdx++;
            }
            break;
        }
        default: break;
    }
}

bool Motor_IsPatternActive(void) { return patternActive || pulseActive; }

void Motor_StopPattern(void) {
    patternActive = false;
    pulseActive = false;
    for (int i = 0; i < MOTOR_NUM; i++) Motor_SetSpeed(i, 0);
}

// Blocking playback

void Motor_RunPattern(MotorPattern pattern) {
    Motor_StartPattern(pattern);
    while (patternActive) { Motor_Update(); delay(5); }
}
