#pragma once
#include "robot.h"
bool_t motor_enabled(unsigned i);
bool_t motor_online(const feedback_t *f, unsigned i);
bool_t rc_online(const feedback_t *f);
uint32_t detect_fault(const feedback_t *f);
void detect_task(void const *arg);
