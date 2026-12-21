#ifndef FOC_ZT_TRACKING_H
#define FOC_ZT_TRACKING_H

#include "FOC_Control.h"
#include "PID_Control.h"
#include <stdbool.h>
#include <stdint.h>

void Tracking_Init(void);
void Tracking_Task(void);
void Tracking_Reset(void);
void Tracking_SetEnabled(uint8_t enabled);
uint8_t Tracking_IsEnabled(void);
void Tracking_InputUpdate(int16_t error, bool valid);
PID_TypeDef *Tracking_GetPid(FOC_Axis axis);

#endif
