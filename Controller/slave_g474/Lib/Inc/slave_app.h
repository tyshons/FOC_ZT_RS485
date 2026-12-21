#ifndef SLAVE_APP_H
#define SLAVE_APP_H

#include "main.h"
#include "FOC_Control.h"

#ifndef SLAVE_AXIS
#error "Set SLAVE_AXIS to 0 (horizontal) or 1 (pitch)"
#endif

_Static_assert(SLAVE_AXIS == 0 || SLAVE_AXIS == 1, "Invalid slave axis");
#define LOCAL_AXIS ((FOC_Axis)SLAVE_AXIS)

void Slave_Init(void);
void Slave_Task(void);

typedef void (*SlaveReport)(const uint8_t *bytes, uint8_t size);
void SlaveLegacy_Handle(const uint8_t *frame, uint8_t size, SlaveReport report);

#endif
