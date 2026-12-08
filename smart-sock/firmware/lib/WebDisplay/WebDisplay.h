#ifndef WEBDISPLAY_H
#define WEBDISPLAY_H

#include <Arduino.h>

void WebDisplay_Begin(void);
void WebDisplay_Loop(void);
uint8_t WebDisplay_GetMode(void);
float WebDisplay_GetStrideLengthCm(void);

#endif
