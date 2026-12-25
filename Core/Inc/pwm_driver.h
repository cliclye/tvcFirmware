#pragma once

#include <stdint.h>
#include <stdbool.h>

/* All outputs start inactive. A zero width keeps the output inactive. */
void EasyTVC_PWM_Init(void);
void EasyTVC_PWM_SetChannel(uint8_t channel, uint16_t pulse_us);
